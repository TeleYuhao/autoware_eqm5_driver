#include "mgr_camera_raw.h"

#include "eqm5_camera/camera_naming.h"
#include "libyuv.h"
#include "vin_log.h"

#ifdef TZTEK_V4L2_DMA
#include "NvBufSurface.h"
#endif

namespace
{

#ifdef TZTEK_V4L2_DMA
NvBufSurf::NvCommonTransformParams makeTransformParams(int width, int height)
{
  NvBufSurf::NvCommonTransformParams tparams{};
  tparams.src_width = static_cast<uint32_t>(width);
  tparams.src_height = static_cast<uint32_t>(height);
  tparams.src_top = 0;
  tparams.src_left = 0;
  tparams.dst_width = static_cast<uint32_t>(width);
  tparams.dst_height = static_cast<uint32_t>(height);
  tparams.dst_top = 0;
  tparams.dst_left = 0;
  tparams.flag = static_cast<NvBufSurfTransform_Transform_Flag>(
    NVBUFSURF_TRANSFORM_FILTER | NVBUFSURF_TRANSFORM_CROP_SRC | NVBUFSURF_TRANSFORM_CROP_DST);
  tparams.flip = NvBufSurfTransform_None;
  tparams.filter = NvBufSurfTransformInter_Nearest;
  return tparams;
}
#endif

}  // namespace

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

bool CMgrCameraRaw::configureVicSession()
{
#ifdef TZTEK_V4L2_DMA
  NvBufSurfTransformConfigParams session_params{};
  session_params.compute_mode = NvBufSurfTransformCompute_VIC;
  session_params.gpu_id = 0;
  session_params.cuda_stream = nullptr;
  return NvBufSurfTransformSetSessionParams(&session_params) == NvBufSurfTransformError_Success;
#else
  return false;
#endif
}

bool CMgrCameraRaw::allocAndProbeVicPool(int probe_src_fd, int color_format)
{
#ifdef TZTEK_V4L2_DMA
  const auto fmt = static_cast<NvBufSurfaceColorFormat>(color_format);
  NvBufSurfaceAllocateParams dst_params{};
  dst_params.params.width = static_cast<uint32_t>(m_dwWidth);
  dst_params.params.height = static_cast<uint32_t>(m_dwHeight);
  dst_params.params.memType = NVBUF_MEM_SURFACE_ARRAY;
  dst_params.params.layout = NVBUF_LAYOUT_PITCH;
  dst_params.params.colorFormat = fmt;
  dst_params.memtag = NvBufSurfaceTag_VIDEO_CONVERT;

  m_pool.assign(kRawPoolSlots, RawSlot{});
  for (std::size_t i = 0; i < kRawPoolSlots; ++i) {
    NvBufSurface * dst_surf = nullptr;
    if (NvBufSurfaceAllocate(&dst_surf, 1, &dst_params) != 0 ||
      dst_surf == nullptr || dst_surf->surfaceList == nullptr)
    {
      if (dst_surf != nullptr) {
        NvBufSurfaceDestroy(dst_surf);
      }
      destroyVicPool();
      return false;
    }
    dst_surf->numFilled = 1;
    const int fd = static_cast<int>(dst_surf->surfaceList[0].bufferDesc);
    if (fd <= 0) {
      NvBufSurfaceDestroy(dst_surf);
      destroyVicPool();
      return false;
    }
    m_pool[i].dmabuf_fd = fd;
  }

  // 单帧探测：确认 VIC 支持该目标格式转换且可正常 CPU 映射读回
  NvBufSurf::NvCommonTransformParams tparams = makeTransformParams(m_dwWidth, m_dwHeight);
  if (NvBufSurf::NvTransform(&tparams, probe_src_fd, m_pool[0].dmabuf_fd) != 0) {
    destroyVicPool();
    return false;
  }

  const int bpp = (fmt == NVBUF_COLOR_FORMAT_RGB) ? 3 : 4;
  NvBufSurface * mapped_surf = nullptr;
  bool map_ok = false;
  if (NvBufSurfaceFromFd(m_pool[0].dmabuf_fd, reinterpret_cast<void **>(&mapped_surf)) == 0 &&
    mapped_surf != nullptr && mapped_surf->surfaceList != nullptr)
  {
    if (NvBufSurfaceMap(mapped_surf, 0, 0, NVBUF_MAP_READ) == 0) {
      const uint32_t pitch = (mapped_surf->surfaceList[0].planeParams.pitch[0] > 0)
        ? mapped_surf->surfaceList[0].planeParams.pitch[0]
        : mapped_surf->surfaceList[0].pitch;
      map_ok = (NvBufSurfaceSyncForCpu(mapped_surf, 0, 0) == 0) &&
        (mapped_surf->surfaceList[0].mappedAddr.addr[0] != nullptr) &&
        (pitch >= static_cast<uint32_t>(m_dwWidth) * static_cast<uint32_t>(bpp));
      NvBufSurfaceUnMap(mapped_surf, 0, 0);
    }
  }
  if (!map_ok) {
    destroyVicPool();
    return false;
  }
  return true;
#else
  (void)probe_src_fd;
  (void)color_format;
  return false;
#endif
}

void CMgrCameraRaw::destroyVicPool()
{
#ifdef TZTEK_V4L2_DMA
  for (auto & slot : m_pool) {
    if (slot.dmabuf_fd > 0) {
      NvBufSurf::NvDestroy(slot.dmabuf_fd);
      slot.dmabuf_fd = -1;
    }
  }
#endif
}

/* 探测 VIC 能力、分配帧池并启动发布线程。返回：成功 true / 失败 false */
bool CMgrCameraRaw::Init()
{
  if (m_dwWidth <= 0 || m_dwHeight <= 0) {
    debug_err("raw Init invalid size %dx%d\n", m_dwWidth, m_dwHeight);
    return false;
  }
  if (m_bRun.load() || !m_pool.empty()) {
    Release();
  }

  // 话题名：相机序号优先用配置端口排名（端口不连续时 pipeid+1 会编错号），未知时退回用管道号
  const int n_cam_idx = (m_nCamIdx >= 0) ? m_nCamIdx : m_dwChan;
  m_pPublisher = eqm5_camera::make_raw_publisher(
    node_, eqm5_camera::raw_topic(n_cam_idx), n_cam_idx, m_dwWidth, m_dwHeight,
    qos_, stamp_offset_ns_);

  m_convertMode = eqm5_camera::RawConvertMode::CpuFallback;

#ifdef TZTEK_V4L2_DMA
  // 分配临时 YUYV 源表面完成 1 帧 VIC 格式探测：RGB 优先，不支持则自动降级 BGRA
  NvBufSurface * probe_src_surf = nullptr;
  NvBufSurfaceAllocateParams src_params{};
  src_params.params.width = static_cast<uint32_t>(m_dwWidth);
  src_params.params.height = static_cast<uint32_t>(m_dwHeight);
  src_params.params.memType = NVBUF_MEM_SURFACE_ARRAY;
  src_params.params.layout = NVBUF_LAYOUT_PITCH;
  src_params.params.colorFormat = NVBUF_COLOR_FORMAT_YUYV;
  src_params.memtag = NvBufSurfaceTag_VIDEO_CONVERT;

  if (configureVicSession() &&
    NvBufSurfaceAllocate(&probe_src_surf, 1, &src_params) == 0 &&
    probe_src_surf != nullptr && probe_src_surf->surfaceList != nullptr)
  {
    probe_src_surf->numFilled = 1;
    const int probe_src_fd = static_cast<int>(probe_src_surf->surfaceList[0].bufferDesc);
    if (probe_src_fd > 0) {
      m_convertMode = eqm5_camera::select_raw_convert_mode(
        [&]() {
          return allocAndProbeVicPool(probe_src_fd, static_cast<int>(NVBUF_COLOR_FORMAT_RGB));
        },
        [&]() {
          return allocAndProbeVicPool(probe_src_fd, static_cast<int>(NVBUF_COLOR_FORMAT_BGRA));
        });
      NvBufSurf::NvDestroy(probe_src_fd);
    } else {
      NvBufSurfaceDestroy(probe_src_surf);
    }
  } else if (probe_src_surf != nullptr) {
    NvBufSurfaceDestroy(probe_src_surf);
  }
#endif

  if (!eqm5_camera::uses_hardware_vic(m_convertMode)) {
    m_pool.assign(kRawPoolSlots, RawSlot{});
    const std::size_t yuv_bytes =
      static_cast<std::size_t>(m_dwWidth) * static_cast<std::size_t>(m_dwHeight) * 3 / 2;
    for (auto & slot : m_pool) {
      slot.yuv.resize(yuv_bytes);
    }
  }

  const char * mode_name =
    (m_convertMode == eqm5_camera::RawConvertMode::VicRgb)
      ? "VIC_RGB"
      : (m_convertMode == eqm5_camera::RawConvertMode::VicBgra ? "VIC_BGRA+ARGBToRAW"
                                                               : "CPU_libyuv_fallback");
  debug_info("raw chan=%d init mode=%s (%dx%d)\n", m_dwChan, mode_name, m_dwWidth, m_dwHeight);

  m_poolSync = std::make_unique<eqm5_camera::FramePool>(kRawPoolSlots);
  m_bRun = true;
  m_thread = std::thread(&CMgrCameraRaw::PubRoutine, this);
  return true;
}

/* 先停帧池与发布线程，再销毁 VIC 表面与发布者。返回：成功 true */
bool CMgrCameraRaw::Release()
{
  if (m_bRun.exchange(false)) {
    if (m_poolSync) {
      m_poolSync->stop();
    }
    if (m_thread.joinable()) {
      m_thread.join();
    }
  }
  destroyVicPool();
  m_poolSync.reset();
  m_pool.clear();
  m_pPublisher.reset();
  m_convertMode = eqm5_camera::RawConvertMode::CpuFallback;
  return true;
}

/*
 * 保存图像帧（采集回调线程调用）
 * - VIC 路径：FrameGate 放行且池有空闲槽时同步 VIC 转换入池，立即返回以归还 V4L2 缓冲
 * - CPU 回退路径：YUY2→I420 拷入池槽；池满直接丢弃本帧不反压 V4L2
 */
bool CMgrCameraRaw::Save(
  int n_chan, struct timespec st_time, int n_width, int n_height,
  unsigned char * p_data, int n_datalen, int dmabuff_fd)
{
  (void)n_chan;
  (void)n_datalen;
  if (!m_bRun.load() || !m_poolSync) {
    return false;
  }

  const bool use_vic = eqm5_camera::uses_hardware_vic(m_convertMode) && (dmabuff_fd >= 0);
  if (!use_vic && p_data == nullptr) {
    return false;
  }

  // 分辨率与构造不符说明帧池尺寸不匹配，拒绝（防越界写）
  if (n_width != m_dwWidth || n_height != m_dwHeight) {
    debug_err("raw Save size %dx%d != init %dx%d, drop\n", n_width, n_height, m_dwWidth, m_dwHeight);
    return false;
  }

  const auto status = eqm5_camera::dispatch_raw_slot(
    m_FrameGate, *m_poolSync, st_time,
    [&](int idx) -> bool {
      RawSlot & slot = m_pool[static_cast<std::size_t>(idx)];
#ifdef TZTEK_V4L2_DMA
      if (use_vic) {
        if (!configureVicSession()) {
          return false;
        }
        NvBufSurf::NvCommonTransformParams tparams = makeTransformParams(m_dwWidth, m_dwHeight);
        if (NvBufSurf::NvTransform(&tparams, dmabuff_fd, slot.dmabuf_fd) != 0) {
          debug_err("raw VIC NvTransform failed (chan=%d, src_fd=%d, dst_fd=%d)\n",
            m_dwChan, dmabuff_fd, slot.dmabuf_fd);
          return false;
        }
        slot.from_vic = true;
        slot.ts = st_time;
        return true;
      }
#endif
      const std::size_t yuv_bytes =
        static_cast<std::size_t>(n_width) * static_cast<std::size_t>(n_height) * 3 / 2;
      if (slot.yuv.size() < yuv_bytes) {
        slot.yuv.resize(yuv_bytes);
      }
      libyuv::YUY2ToI420(
        p_data, 2 * n_width,                                       // YUY2 数据及步长
        slot.yuv.data(), n_width,                                  // Y 分量
        slot.yuv.data() + n_width * n_height, n_width / 2,         // U 分量
        slot.yuv.data() + 5 * n_width * n_height / 4, n_width / 2,  // V 分量
        n_width, n_height);
      slot.from_vic = false;
      slot.ts = st_time;
      return true;
    });

  return status != eqm5_camera::RawDispatchStatus::FillFailed;
}

/*
 * 发布线程主体：出队 →（VIC RGB 行拷 / VIC BGRA ARGBToRAW 剥离 / CPU I420ToRAW）→ 直填发布
 */
void CMgrCameraRaw::PubRoutine()
{
  const std::size_t rgb_bytes =
    static_cast<std::size_t>(m_dwWidth) * static_cast<std::size_t>(m_dwHeight) * 3;

  while (m_bRun.load()) {
    const int idx = m_poolSync ? m_poolSync->take() : -1;
    if (idx < 0 || !m_bRun.load()) {
      break;
    }

    RawSlot & slot = m_pool[static_cast<std::size_t>(idx)];
    if (m_pPublisher) {
#ifdef TZTEK_V4L2_DMA
      if (slot.from_vic && slot.dmabuf_fd > 0) {
        NvBufSurface * surf = nullptr;
        if (NvBufSurfaceFromFd(slot.dmabuf_fd, reinterpret_cast<void **>(&surf)) == 0 &&
          surf != nullptr && surf->surfaceList != nullptr)
        {
          if (NvBufSurfaceMap(surf, 0, 0, NVBUF_MAP_READ) == 0) {
            if (NvBufSurfaceSyncForCpu(surf, 0, 0) == 0) {
              const auto * src =
                static_cast<const unsigned char *>(surf->surfaceList[0].mappedAddr.addr[0]);
              const uint32_t raw_pitch = (surf->surfaceList[0].planeParams.pitch[0] > 0)
                ? surf->surfaceList[0].planeParams.pitch[0]
                : surf->surfaceList[0].pitch;
              const int src_pitch = static_cast<int>(raw_pitch);
              if (src != nullptr && src_pitch > 0) {
                m_pPublisher->PublishDirect(
                  slot.ts, rgb_bytes,
                  [this, src, src_pitch, rgb_bytes](unsigned char * dst, std::size_t) -> int {
                    if (m_convertMode == eqm5_camera::RawConvertMode::VicRgb) {
                      if (!eqm5_camera::copy_rgb24_with_pitch(
                            src, src_pitch, dst, m_dwWidth, m_dwHeight))
                      {
                        return -1;
                      }
                    } else {
                      // VicBgra：VIC 输出 BGRA 内存序（对应 libyuv ARGB），仅做 4→3 字节剥离为 rgb8
                      if (libyuv::ARGBToRAW(
                            src, src_pitch, dst, 3 * m_dwWidth, m_dwWidth, m_dwHeight) != 0)
                      {
                        return -1;
                      }
                    }
                    return static_cast<int>(rgb_bytes);
                  });
              }
            }
            NvBufSurfaceUnMap(surf, 0, 0);
          }
        }
      } else
#endif
      {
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
    }

    if (m_poolSync) {
      m_poolSync->recycle(idx);
    }
  }
}
