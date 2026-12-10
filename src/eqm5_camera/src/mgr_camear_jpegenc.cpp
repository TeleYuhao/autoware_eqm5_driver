#include "mgr_camera_jpegenc.h"

#include "eqm5_camera/camera_naming.h"
#include "libyuv.h"

/*
 * JPEG 编码完成回调（SDK 编码线程调用）：按 FIFO 弹出该帧时间戳并发布。
 * 发布器无订阅/定时器，rclcpp::spin 由节点主线程统一驱动，回调里不需要
 * spin_some（旧 ros2_demo 的 spin_some 属冗余调用，随单节点化移除）。
 */
void CALLBACK JpegEncCallBack(unsigned char * data, int datalen, void * userdata)
{
  CMgrCameraJpegEnc * p_oper = static_cast<CMgrCameraJpegEnc *>(userdata);
  if (p_oper == nullptr) {
    return;
  }

  struct timespec st_time;
  {
    std::lock_guard<std::mutex> lock(p_oper->m_mutex);
    if (p_oper->m_qFrameTs.empty()) {
      return;
    }
    st_time = p_oper->m_qFrameTs.front();
    p_oper->m_qFrameTs.pop();
  }

  if (p_oper->m_pPublisher) {
    p_oper->m_pPublisher->Publisher(st_time, data, datalen);
  }
}

CMgrCameraJpegEnc::CMgrCameraJpegEnc(
  rclcpp::Node::SharedPtr node, int dw_chan, int dw_width, int dw_height, int dw_quality,
  int dw_fps_cap, int dw_cam_idx, const eqm5_camera::PublisherQos & qos, long long stamp_offset_ns)
: node_(node),
  m_dwChan(dw_chan),
  m_dwWidth(dw_width),
  m_dwHeight(dw_height),
  m_dwQuality(dw_quality),
  m_nCamIdx(dw_cam_idx)
{
  m_FrameGate.set_cap(dw_fps_cap);
  m_pPublisher = eqm5_camera::make_compressed_publisher(
    node, eqm5_camera::compressed_topic((m_nCamIdx >= 0) ? m_nCamIdx : m_dwChan),
    (m_nCamIdx >= 0) ? m_nCamIdx : m_dwChan, dw_width, dw_height, qos, stamp_offset_ns);
}

CMgrCameraJpegEnc::~CMgrCameraJpegEnc()
{
  shutdown();
}

/* 创建 JPEG 编码器句柄（参数与旧版一致：实时编码、GPU0、质量 75） */
bool CMgrCameraJpegEnc::createHandle()
{
  JPEGENC_PARA para;
  memset(&para, 0, sizeof(para));
  para.pixfmt = 0;      // 默认像素格式
  para.userbuf = 1;     // 使用用户提供的缓冲区
  para.bufsize = 0;     // 自动计算缓冲区大小
  para.width = m_dwWidth;
  para.height = m_dwHeight;
  para.quality = m_dwQuality;
  para.mode = 2;        // 模式 2 = 实时编码
  para.gpuid = 0;       // GPU 0 加速

  m_pEncHandle = JPEGENC_CreateHandle(&para);
  if (m_pEncHandle == nullptr) {
    debug_err("JPEGENC_CreateHandle failed, chan[%d]\n", m_dwChan);
    return false;
  }
  JPEGENC_SetDataCallBack(m_pEncHandle, JpegEncCallBack, this);
  return true;
}

bool CMgrCameraJpegEnc::Init()
{
  m_slots.resize(kSlotCount);
  const size_t yuv_len = static_cast<size_t>(m_dwWidth) * m_dwHeight * 3 / 2;
  for (auto & slot : m_slots) {
    slot.yuv.resize(yuv_len);
  }

  if (!createHandle()) {
    return false;
  }

  // 编码线程默认 SCHED_OTHER（刻意不设 RT，与 cb8cba2 相机 RT 治理口径一致）
  m_encThread = std::thread(&CMgrCameraJpegEnc::EncRoutine, this);
  return true;
}

bool CMgrCameraJpegEnc::Release()
{
  shutdown();
  return true;
}

/*
 * 停帧池（take 立即返回 -1，在途帧弃置）→ join 编码线程 → 销毁句柄。
 * 顺序不可换：编码线程正在 InputData 时销毁句柄是崩溃路径。
 * 幂等：Release() 与析构都会走到，二次调用为空操作。
 */
void CMgrCameraJpegEnc::shutdown()
{
  m_pool.stop();
  if (m_encThread.joinable()) {
    m_encThread.join();
  }
  destroyHandle();
}

/*
 * 保存图像帧（采集回调线程调用）：限流 → 取槽 → YUY2→I420 入槽（有界、
 * 锁外——槽位独占）→ 入就绪队列即返回。送编码由编码线程异步完成。
 * pData 为 YUY2 格式；采集缓冲在回调返回后即被复用，转换在本函数内完成。
 */
bool CMgrCameraJpegEnc::Save(
  int n_chan, struct timespec st_time, int n_width, int n_height,
  unsigned char * p_data, int n_datalen, int dmabuff_fd)
{
  (void)n_chan;
  (void)n_datalen;
  (void)dmabuff_fd;
  if (p_data == nullptr) {
    return false;
  }

  // 发布帧率限流：被丢弃的帧直接跳过转换与编码（在编码前限流以省 CPU）
  if (!m_FrameGate.allow(st_time)) {
    return true;
  }

  // 分辨率与构造不符说明槽尺寸不匹配，拒绝（防越界写）
  if (n_width != m_dwWidth || n_height != m_dwHeight) {
    debug_err("jpeg Save size %dx%d != init %dx%d, drop\n", n_width, n_height, m_dwWidth, m_dwHeight);
    return false;
  }

  const int idx = m_pool.try_acquire();
  if (idx < 0) {
    // 帧池满 = 编码线程跟不上，丢本帧保已入队帧的时序（限频日志防刷屏）
    ++m_nDropped;
    if (m_nDropped == 1 || m_nDropped % 100 == 0) {
      debug_warn("chan[%d] jpeg pool full, dropped %ld frame(s)\n", m_dwChan, m_nDropped);
    }
    return true;
  }

  JpegSlot & slot = m_slots[idx];
  libyuv::YUY2ToI420(
    p_data, 2 * n_width,                                       // YUY2 数据及步长
    slot.yuv.data(), n_width,                                  // Y 分量
    slot.yuv.data() + n_width * n_height, n_width / 2,         // U 分量
    slot.yuv.data() + 5 * n_width * n_height / 4, n_width / 2, // V 分量
    n_width, n_height);
  slot.ts = st_time;

  m_pool.submit(idx);
  return true;
}

/*
 * 编码线程主体：出队 → 送硬件编码 → 成功则 ts 入 FIFO（编码回调同序弹出）
 * → 还槽。InputData 失败的帧无回调消费对应 ts，不入队（FIFO 不错位）。
 *
 * 锁序与旧版严格一致：m_mutex 横跨 InputData 与 push——SDK 回调可能在
 * InputData 返回前就触发，若 push 前不挡住回调，其会弹空队（静默丢发布）
 * 或弹出前帧 ts（全链错位一帧）。采集线程已不碰此锁，持锁跨 SDK 调用
 * 无反压代价。
 */
void CMgrCameraJpegEnc::EncRoutine()
{
  const int yuv_len = static_cast<int>(static_cast<size_t>(m_dwWidth) * m_dwHeight * 3 / 2);
  int idx;
  while ((idx = m_pool.take()) >= 0) {
    std::lock_guard<std::mutex> lock(m_mutex);
    if (JPEGENC_InputData(m_pEncHandle, m_slots[idx].yuv.data(), yuv_len) < 0) {
      debug_err("JPEGENC_InputData failed\n");
    } else {
      m_qFrameTs.push(m_slots[idx].ts);  // 时间戳入队，与编码回调同序弹出
    }
    m_pool.recycle(idx);
  }
}

bool CMgrCameraJpegEnc::destroyHandle()
{
  if (m_pEncHandle) {
    JPEGENC_DestroyHandle(m_pEncHandle);
    m_pEncHandle = nullptr;
  }
  return true;
}
