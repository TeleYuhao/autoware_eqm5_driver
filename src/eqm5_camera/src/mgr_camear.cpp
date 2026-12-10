#include "mgr_camera.h"

#include <sys/time.h>

#include <cstdlib>

#include <chrono>

CCameraMgr::CCameraMgr(
  rclcpp::Node::SharedPtr node, int dw_pipe_id, int dw_video_index, int dw_width, int dw_height,
  int dw_fps, int format, int dw_cam_idx, const CameraChainConfig & cfg)
: node_(node),
  m_dwHeight(dw_height),
  m_dwWidth(dw_width),
  m_nChan(dw_pipe_id),
  m_nFps(dw_fps),
  m_nCamIdx(dw_cam_idx),
  m_dwFormat(format),
  m_dwVideoIndex(dw_video_index),
  cfg_(cfg)
{
}

CCameraMgr::~CCameraMgr()
{
  // 采集先停（回调不再进入），再撤发布链（raw 析构会停发布线程）
  if (m_pCameraBase) {
    m_pCameraBase->StopAcquire();
    delete m_pCameraBase;
    m_pCameraBase = nullptr;
  }
  delete m_pCameraraw;
  m_pCameraraw = nullptr;
  delete m_pCamerajpeg;
  m_pCamerajpeg = nullptr;
}

/* 初始化采集与发布句柄。返回：成功 true / 失败 false */
bool CCameraMgr::Init()
{
  if (!creatHandle()) {
    return false;
  }
  return initHandle();
}

/* 开始采集 */
void CCameraMgr::Start()
{
  m_pCameraBase->StartAcquire();
}

/* 创建采集与发布句柄。返回：成功 true / 失败 false */
bool CCameraMgr::creatHandle()
{
  /* 取图句柄：最基础的功能 */
  m_pCameraBase = new CV4l2Cam(m_nChan, m_dwVideoIndex, m_dwWidth, m_dwHeight, m_nFps, m_dwFormat);

  /* 发布句柄：raw(rgb8 直喂) 或 jpeg(压缩/录包)，运行模式来自节点参数 format */
  if (cfg_.use_raw) {
    m_pCameraraw = new CMgrCameraRaw(
      node_, m_nChan, m_dwWidth, m_dwHeight, cfg_.fps_cap, m_nCamIdx,
      cfg_.qos, cfg_.stamp_offset_ns);
  } else {
    m_pCamerajpeg = new CMgrCameraJpegEnc(
      node_, m_nChan, m_dwWidth, m_dwHeight, 75, cfg_.fps_cap, m_nCamIdx,
      cfg_.qos, cfg_.stamp_offset_ns);  // 压缩质量 75%，与旧版一致
  }
  return true;
}

/* 初始化各类句柄 */
bool CCameraMgr::initHandle()
{
  if (m_pCameraraw) {
    // raw 链须在 V4L2 Init 前探测 VIC：启用硬件转换时跳过采集缓冲 CPU 映射与同步
    if (!m_pCameraraw->Init()) {
      return false;
    }
    if (m_pCameraraw->UsesHardwareVic()) {
      m_pCameraBase->SetSkipCpuMap(true);
    }
  }
  if (m_pCamerajpeg) {
    if (!m_pCamerajpeg->Init()) {  // 先初始化 JPEG 编码链（探测并分配 VIC/NVJPG 硬件资源）
      return false;
    }
    if (m_pCamerajpeg->UsesHwDmabuf()) {
      m_pCameraBase->SetSkipCpuMap(true);  // 硬件直通免采集缓冲 CPU 映射与缓存同步（须在 Init() 前设置）
    }
  }
  m_pCameraBase->Init();
  setCamPublish();
  return true;
}

/* 设置相机数据回调函数 */
void CCameraMgr::setCamPublish()
{
  m_pCameraBase->SetDataCallback(CCameraMgr::callbackImage, this);
}

/*
 * 图像数据回调函数（SDK 采集线程调用）
 * 打帧间隔/延迟统计日志后送发布链：jpeg → 硬件编码；raw → 限流入池。
 */
void CCameraMgr::callbackImage(
  int n_chan, struct timespec st_time, int n_width, int n_height,
  unsigned char * p_data, int n_datalen, int n_dmabuff_fd, void * p_user_data)
{
  CCameraMgr * p_cam_mgr = static_cast<CCameraMgr *>(p_user_data);
  if (p_cam_mgr == nullptr) {
    return;
  }

  struct timeval tv;
  gettimeofday(&tv, nullptr);
  struct timespec stv;
  stv.tv_sec = tv.tv_sec;
  stv.tv_nsec = tv.tv_usec * 1000;

  // rtcpu 时间戳（毫秒）
  long ll_timestamp = st_time.tv_sec * 1000 + st_time.tv_nsec / 1000000;

  // sys 上下两帧帧间隔（毫秒）
  long ll_sys_diff = stv.tv_sec * 1000 + stv.tv_nsec / 1000000 - p_cam_mgr->m_oldllTimestamp;
  p_cam_mgr->m_oldllTimestamp = stv.tv_sec * 1000 + stv.tv_nsec / 1000000;

  // rtcpu 上下两帧帧间隔（毫秒）
  long dw_diff = ll_timestamp - p_cam_mgr->m_llTimestamp;
  p_cam_mgr->m_llTimestamp = st_time.tv_sec * 1000 + st_time.tv_nsec / 1000000;

  // 当前系统时间-rtcpu 时间（延迟）
  long diff_ms = stv.tv_sec * 1000 + stv.tv_nsec / 1000000 - ll_timestamp;

  // 逐帧延迟日志默认关（7路×10fps ≈ 70行/秒刷屏，vin_log.h 宏无级别开关且
  // 是 vendor 文件不可改）；环境变量 CAMERA_FRAME_LOG=1 打开（延迟标定用，
  // 配套工具 tools/calib/calib_camera_latency.py）
  static const bool s_frame_log_on =
    []() {
      const char * env = std::getenv("CAMERA_FRAME_LOG");
      return env != nullptr && env[0] == '1';
    }();
  if (s_frame_log_on) {
    debug_info(
      "[chan:%d]: frametime:%ld.%09ld,systime:%ld.%09ld,delay:%ldms interval:%ldms,llsysDiff:%ldms\n",
      n_chan, st_time.tv_sec, st_time.tv_nsec, stv.tv_sec, stv.tv_nsec, diff_ms, dw_diff,
      ll_sys_diff);
  }
  p_cam_mgr->m_llFrame++;

  /* 送入发布链（透传 dmabuff_fd 供后续 VIC/NVJPG 硬件路径消费，同时保留指针回退） */
  if (p_cam_mgr->m_pCamerajpeg) {
    p_cam_mgr->m_pCamerajpeg->Save(
      n_chan, st_time, n_width, n_height, p_data, n_datalen, n_dmabuff_fd);
  }
  if (p_cam_mgr->m_pCameraraw) {
    p_cam_mgr->m_pCameraraw->Save(
      n_chan, st_time, n_width, n_height, p_data, n_datalen, n_dmabuff_fd);
  }
}
