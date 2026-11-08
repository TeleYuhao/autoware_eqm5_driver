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
  m_pPublisher = std::make_shared<eqm5_camera::CompressedImagePublisher>(
    node, eqm5_camera::compressed_topic((m_nCamIdx >= 0) ? m_nCamIdx : m_dwChan),
    (m_nCamIdx >= 0) ? m_nCamIdx : m_dwChan, dw_width, dw_height, qos, stamp_offset_ns);
}

CMgrCameraJpegEnc::~CMgrCameraJpegEnc()
{
  destroyHandle();
  delete[] m_pYuv;
  m_pYuv = nullptr;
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
  m_pYuv = new unsigned char[m_dwWidth * m_dwHeight * 3 / 2];
  if (m_pYuv == nullptr) {
    debug_err("alloc yuv buffer failed.\n");
    return false;
  }
  return createHandle();
}

bool CMgrCameraJpegEnc::Release()
{
  return destroyHandle();
}

/*
 * 保存图像帧（采集回调线程调用）：限流 → YUY2→I420（编码器要求）→ 送硬件编码。
 * pData 为 YUY2 格式；采集缓冲在回调返回后即被复用，转换在本函数内同步完成。
 */
bool CMgrCameraJpegEnc::Save(
  int n_chan, struct timespec st_time, int n_width, int n_height,
  unsigned char * p_data, int n_datalen)
{
  (void)n_chan;
  (void)n_datalen;
  if (p_data == nullptr) {
    return false;
  }

  // 发布帧率限流：被丢弃的帧直接跳过转换与编码（在编码前限流以省 CPU）
  if (!m_FrameGate.allow(st_time)) {
    return true;
  }

  std::lock_guard<std::mutex> lock(m_mutex);  // 保护 YUV 转换与送编码

  libyuv::YUY2ToI420(
    p_data, 2 * n_width,                                       // YUY2 数据及步长
    m_pYuv, n_width,                                           // Y 分量
    m_pYuv + n_width * n_height, n_width / 2,                  // U 分量
    m_pYuv + 5 * n_width * n_height / 4, n_width / 2,          // V 分量
    n_width, n_height);

  if (JPEGENC_InputData(m_pEncHandle, m_pYuv, n_width * n_height * 3 / 2) < 0) {
    debug_err("JPEGENC_InputData failed\n");
    return false;
  }
  m_qFrameTs.push(st_time);  // 时间戳入队，与编码回调同序弹出
  return true;
}

bool CMgrCameraJpegEnc::destroyHandle()
{
  if (m_pEncHandle) {
    JPEGENC_DestroyHandle(m_pEncHandle);
    m_pEncHandle = nullptr;
  }
  return true;
}
