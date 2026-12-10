#include "mgr_camera_jpegenc.h"

#include <cstdlib>
#include <cstring>
#include <limits>
#include <string>

#include "eqm5_camera/camera_naming.h"
#if defined(EQM5_HAS_JETSON_MMAPI)
#include "NvBufSurface.h"
#include "NvJpegEncoder.h"
#else
#include "libyuv.h"
#endif

#if !defined(EQM5_HAS_JETSON_MMAPI)
/*
 * JPEG 编码完成回调（回退路径 SDK 编码线程调用）：按 FIFO 弹出该帧时间戳并发布。
 * 发布器无订阅/定时器，rclcpp::spin 由节点主线程统一驱动，回调里不需要 spin_some。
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
#endif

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

bool CMgrCameraJpegEnc::createHandle()
{
#if defined(EQM5_HAS_JETSON_MMAPI)
  if (m_dwWidth <= 0 || m_dwHeight <= 0) {
    debug_err("chan[%d] invalid size %dx%d for hw jpeg\n", m_dwChan, m_dwWidth, m_dwHeight);
    return false;
  }

  m_slots.resize(kSlotCount);
  NvBufSurf::NvCommonAllocateParams alloc_params{};
  alloc_params.width = static_cast<uint32_t>(m_dwWidth);
  alloc_params.height = static_cast<uint32_t>(m_dwHeight);
  alloc_params.colorFormat = NVBUF_COLOR_FORMAT_YUV420;
  alloc_params.layout = NVBUF_LAYOUT_PITCH;
  alloc_params.memType = NVBUF_MEM_SURFACE_ARRAY;
  alloc_params.memtag = NvBufSurfaceTag_JPEG;

  for (int i = 0; i < kSlotCount; ++i) {
    int fd = -1;
    if (NvBufSurf::NvAllocate(&alloc_params, 1, &fd) != 0 || fd <= 0) {
      debug_err("chan[%d] NvBufSurf::NvAllocate(YUV420) slot %d failed\n", m_dwChan, i);
      destroyHandle();
      return false;
    }
    m_slots[i].dmabuf_fd = fd;
  }

  const std::string enc_name = "jpegenc_ch" + std::to_string(m_dwChan);
  m_pJpegEnc = NvJPEGEncoder::createJPEGEncoder(enc_name.c_str());
  if (m_pJpegEnc == nullptr) {
    debug_err("chan[%d] NvJPEGEncoder::createJPEGEncoder failed\n", m_dwChan);
    destroyHandle();
    return false;
  }

  // 复用 malloc 缓冲接收 encodeFromFd 输出（即使编码库按需 realloc 也安全）
  m_outBufCap = static_cast<unsigned long>(m_dwWidth) * static_cast<unsigned long>(m_dwHeight) * 3UL / 2UL;
  m_pOutBuf = static_cast<unsigned char *>(std::malloc(m_outBufCap));
  if (m_pOutBuf == nullptr) {
    debug_err("chan[%d] malloc jpeg out buffer (%lu bytes) failed\n", m_dwChan, m_outBufCap);
    destroyHandle();
    return false;
  }

  m_bHwEnabled = true;
  return true;
#else
  /* 创建回退 JPEG 编码器句柄（参数与旧版一致：实时编码、GPU0、质量 75） */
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
#endif
}

bool CMgrCameraJpegEnc::Init()
{
#if !defined(EQM5_HAS_JETSON_MMAPI)
  m_slots.resize(kSlotCount);
  const size_t yuv_len = static_cast<size_t>(m_dwWidth) * m_dwHeight * 3 / 2;
  for (auto & slot : m_slots) {
    slot.yuv.resize(yuv_len);
  }
#endif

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
 * 停帧池（take 立即返回 -1，在途帧弃置）→ join 编码线程 → 销毁句柄/表面池。
 * 顺序不可换：编码线程正在编码时销毁句柄或 DMA-BUF 表面是崩溃路径。
 * 幂等：Release() 与析构都会走到，二次调用为空操作。
 */
void CMgrCameraJpegEnc::shutdown()
{
  m_pool.stop();
  if (m_encThread.joinable()) {
    m_encThread.join();
  }
  destroyHandle();
  m_pPublisher.reset();
}

bool CMgrCameraJpegEnc::Save(
  int n_chan, struct timespec st_time, int n_width, int n_height,
  unsigned char * p_data, int n_datalen, int dmabuff_fd)
{
  (void)n_chan;
  (void)n_datalen;

#if defined(EQM5_HAS_JETSON_MMAPI)
  (void)p_data;
  if (!m_bHwEnabled || dmabuff_fd < 0) {
    return false;
  }
#else
  (void)dmabuff_fd;
  if (p_data == nullptr) {
    return false;
  }
#endif

  // 发布帧率限流：被丢弃的帧直接跳过转换与编码（省 VIC/CPU 与 NVJPG 负载）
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

#if defined(EQM5_HAS_JETSON_MMAPI)
  // 采集线程首次设定 VIC 计算后端，随后同步把 V4L2 DMA-BUF 转为 YUV420 入池后立即归还 V4L2 双缓冲
  static thread_local bool s_vic_session_configured = false;
  if (!s_vic_session_configured) {
    NvBufSurfTransformConfigParams cfg{};
    cfg.compute_mode = NvBufSurfTransformCompute_VIC;
    cfg.gpu_id = 0;
    cfg.cuda_stream = nullptr;
    if (NvBufSurfTransformSetSessionParams(&cfg) != NvBufSurfTransformError_Success) {
      debug_warn("chan[%d] NvBufSurfTransformSetSessionParams(VIC) failed\n", m_dwChan);
    }
    s_vic_session_configured = true;
  }

  NvBufSurf::NvCommonTransformParams transform_params{};
  transform_params.src_top = 0;
  transform_params.src_left = 0;
  transform_params.src_width = static_cast<uint32_t>(n_width);
  transform_params.src_height = static_cast<uint32_t>(n_height);
  transform_params.dst_top = 0;
  transform_params.dst_left = 0;
  transform_params.dst_width = static_cast<uint32_t>(m_dwWidth);
  transform_params.dst_height = static_cast<uint32_t>(m_dwHeight);
  transform_params.flag = NVBUFSURF_TRANSFORM_FILTER;
  transform_params.flip = NvBufSurfTransform_None;
  transform_params.filter = NvBufSurfTransformInter_Nearest;

  if (NvBufSurf::NvTransform(&transform_params, dmabuff_fd, m_slots[idx].dmabuf_fd) != 0) {
    debug_err("chan[%d] NvBufSurf::NvTransform(VIC YUV420) failed, drop\n", m_dwChan);
    m_pool.recycle(idx);
    return false;
  }
  m_slots[idx].ts = st_time;
#else
  JpegSlot & slot = m_slots[idx];
  libyuv::YUY2ToI420(
    p_data, 2 * n_width,                                       // YUY2 数据及步长
    slot.yuv.data(), n_width,                                  // Y 分量
    slot.yuv.data() + n_width * n_height, n_width / 2,         // U 分量
    slot.yuv.data() + 5 * n_width * n_height / 4, n_width / 2, // V 分量
    n_width, n_height);
  slot.ts = st_time;
#endif

  m_pool.submit(idx);
  return true;
}

void CMgrCameraJpegEnc::EncRoutine()
{
#if defined(EQM5_HAS_JETSON_MMAPI)
  int idx;
  while ((idx = m_pool.take()) >= 0) {
    const int src_fd = m_slots[idx].dmabuf_fd;
    const struct timespec ts = m_slots[idx].ts;

    unsigned long encoded_size = m_outBufCap;
    const int enc_ret = m_pJpegEnc->encodeFromFd(
      src_fd, JCS_YCbCr, &m_pOutBuf, encoded_size, m_dwQuality);
    m_pool.recycle(idx);

    if (enc_ret != 0) {
      debug_err("chan[%d] NvJPEGEncoder::encodeFromFd failed (%d)\n", m_dwChan, enc_ret);
      continue;
    }
    if (encoded_size > m_outBufCap) {
      m_outBufCap = encoded_size;
    }
    if (m_pPublisher && m_pOutBuf != nullptr && encoded_size > 0 &&
        encoded_size <= static_cast<unsigned long>(std::numeric_limits<int>::max()))
    {
      const std::size_t bytes = static_cast<std::size_t>(encoded_size);
      m_pPublisher->PublishDirect(
        ts, bytes, [this, bytes](unsigned char * dst, std::size_t) -> int {
          std::memcpy(dst, m_pOutBuf, bytes);
          return static_cast<int>(bytes);
        });
    }
  }
#else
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
#endif
}

bool CMgrCameraJpegEnc::destroyHandle()
{
#if defined(EQM5_HAS_JETSON_MMAPI)
  m_bHwEnabled = false;
  if (m_pJpegEnc != nullptr) {
    delete m_pJpegEnc;
    m_pJpegEnc = nullptr;
  }
  for (auto & slot : m_slots) {
    if (slot.dmabuf_fd > 0) {
      NvBufSurf::NvDestroy(slot.dmabuf_fd);
      slot.dmabuf_fd = -1;
    }
  }
  m_slots.clear();
  if (m_pOutBuf != nullptr) {
    std::free(m_pOutBuf);
    m_pOutBuf = nullptr;
  }
  m_outBufCap = 0;
#else
  if (m_pEncHandle) {
    JPEGENC_DestroyHandle(m_pEncHandle);
    m_pEncHandle = nullptr;
  }
#endif
  return true;
}
