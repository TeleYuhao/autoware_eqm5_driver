#include "mgr_camera_raw.h"

#include "eqm5_camera/camera_naming.h"
#include "libyuv.h"
#include "vin_log.h"

CMgrCameraRaw::CMgrCameraRaw(
  rclcpp::Node::SharedPtr node, int dw_chan, int dw_width, int dw_height, int dw_fps_cap,
  int dw_cam_idx, const eqm5_camera::PublisherQos & qos, long long stamp_offset_ns)
: node_(node), m_dwChan(dw_chan), m_dwWidth(dw_width), m_dwHeight(dw_height), m_nCamIdx(dw_cam_idx),
  qos_(qos), stamp_offset_ns_(stamp_offset_ns)
{
  m_FrameGate.set_cap(dw_fps_cap);  // 发布帧率上限（<=0 不限流），限流丢掉的帧不做拷贝/转换
}

CMgrCameraRaw::~CMgrCameraRaw()
{
  Release();
}

/* 分配帧池并启动发布线程。返回：成功 true / 失败 false */
bool CMgrCameraRaw::Init()
{
  // 话题名：相机序号优先用配置端口排名（端口不连续时 pipeid+1 会编错号），未知时退回用管道号
  int n_cam_idx = (m_nCamIdx >= 0) ? m_nCamIdx : m_dwChan;
  m_pPublisher = eqm5_camera::make_raw_publisher(
    node_, eqm5_camera::raw_topic(n_cam_idx), n_cam_idx, m_dwWidth, m_dwHeight,
    qos_, stamp_offset_ns_);

  // 帧池固定 2 槽，启动前全部挂到空闲列表（倒序入列使槽 0 先被用）
  m_pool.resize(2);
  m_qFree.clear();
  m_qReady.clear();
  for (int i = static_cast<int>(m_pool.size()) - 1; i >= 0; i--) {
    m_pool[i].yuv.resize(static_cast<size_t>(m_dwWidth) * m_dwHeight * 3 / 2);
    m_qFree.push_back(i);
  }

  m_bRun = true;
  m_thread = std::thread(&CMgrCameraRaw::PubRoutine, this);
  return true;
}

/* 停止发布线程并释放发布者。返回：成功 true */
bool CMgrCameraRaw::Release()
{
  if (m_bRun.exchange(false)) {
    {
      // 与等待方同锁再通知：避免"谓词刚查完、还没睡下"窗口里的丢唤醒
      std::lock_guard<std::mutex> lock(m_mutex);
    }
    m_cv.notify_all();
    if (m_thread.joinable()) {
      m_thread.join();
    }
  }
  m_pPublisher.reset();
  return true;
}

/*
 * 保存图像帧（采集回调线程调用）
 * p_data：YUY2 格式数据指针（采集缓冲在回调返回后即被复用，必须在此拷走）
 * n_datalen：数据长度（未用，尺寸以 n_width/n_height 为准）
 */
bool CMgrCameraRaw::Save(
  int n_chan, struct timespec st_time, int n_width, int n_height,
  unsigned char * p_data, int n_datalen, int dmabuff_fd)
{
  (void)n_chan;
  (void)n_datalen;
  (void)dmabuff_fd;
  if (p_data == nullptr) {
    return false;
  }

  // 发布帧率限流：被丢弃的帧直接跳过拷贝与转换（在采集线程里省 CPU）
  if (!m_FrameGate.allow(st_time)) {
    return true;
  }

  // 分辨率与构造不符说明帧池尺寸不匹配，拒绝（防越界写）
  if (n_width != m_dwWidth || n_height != m_dwHeight) {
    debug_err("raw Save size %dx%d != init %dx%d, drop\n", n_width, n_height, m_dwWidth, m_dwHeight);
    return false;
  }

  int idx;
  {
    std::lock_guard<std::mutex> lock(m_mutex);
    if (m_qFree.empty()) {
      // 两槽都在待发布=发布线程跟不上，丢本帧（保住已入队帧的时序，延迟不发散）
      return true;
    }
    idx = m_qFree.back();
    m_qFree.pop_back();
  }

  // YUY2→I420 拷贝在锁外：槽位已独占；采集线程成本与 jpeg 链的 Save 同量级
  RawSlot & slot = m_pool[idx];
  libyuv::YUY2ToI420(
    p_data, 2 * n_width,                                     // YUY2 数据及步长
    slot.yuv.data(), n_width,                                // Y 分量
    slot.yuv.data() + n_width * n_height, n_width / 2,        // U 分量
    slot.yuv.data() + 5 * n_width * n_height / 4, n_width / 2,  // V 分量
    n_width, n_height);
  slot.ts = st_time;

  {
    std::lock_guard<std::mutex> lock(m_mutex);
    m_qReady.push_back(idx);
  }
  m_cv.notify_one();
  return true;
}

/*
 * 发布线程主体：出队 → I420→rgb8 → 发布（锁外转换与 DDS 发布）
 */
void CMgrCameraRaw::PubRoutine()
{
  while (m_bRun.load()) {
    int idx;
    {
      std::unique_lock<std::mutex> lock(m_mutex);
      m_cv.wait(lock, [&] { return !m_bRun.load() || !m_qReady.empty(); });
      if (!m_bRun.load()) {
        break;
      }
      idx = m_qReady.front();
      m_qReady.pop_front();
    }

    RawSlot & slot = m_pool[idx];
    if (m_pPublisher) {
      const std::size_t rgb_bytes = static_cast<std::size_t>(m_dwWidth) * m_dwHeight * 3;
      m_pPublisher->PublishDirect(
        slot.ts, rgb_bytes,
        [this, &slot, rgb_bytes](unsigned char * dst, std::size_t) -> int {
          // I420→rgb8（libyuv I420ToRAW 输出内存序 R,G,B），直写发布器最终消息缓冲
          libyuv::I420ToRAW(
            slot.yuv.data(), m_dwWidth,                                     // Y
            slot.yuv.data() + m_dwWidth * m_dwHeight, m_dwWidth / 2,        // U
            slot.yuv.data() + 5 * m_dwWidth * m_dwHeight / 4, m_dwWidth / 2,  // V
            dst, 3 * m_dwWidth,                                             // rgb8 输出
            m_dwWidth, m_dwHeight);
          return static_cast<int>(rgb_bytes);
        });
    }

    {
      std::lock_guard<std::mutex> lock(m_mutex);
      m_qFree.push_back(idx);
    }
  }
}
