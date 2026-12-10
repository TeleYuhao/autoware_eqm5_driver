#pragma once
/*
 * 单路相机的采集→发布链管理（一个 pipeid 一台）。
 *
 * 线程模型与旧版一致：采集回调线程只做限流 + 入队/送编码（tegra VI 停帧
 * 教训见 mgr_camera_raw.h 头注释），raw 转换与 DDS 发布在独立发布线程。
 * 运行模式（raw/jpeg）、限流、QoS、时间戳补偿由节点参数合成后经
 * CameraChainConfig 传入（旧版经 extern 全局变量，单节点化后收拢）。
 */
#include <memory>
#include <vector>

#include "camera_publish.h"
#include "mgr_camera_jpegenc.h"
#include "mgr_camera_raw.h"
#include "v4l2cam.hpp"

/// 发布链运行配置（由 tztek_camera_node 的 ROS 参数合成）
struct CameraChainConfig
{
  int fps_cap = 0;       ///< 发布帧率上限（<=0 不限流；采集帧率不变）
  bool use_raw = false;  ///< true=raw rgb8 直喂；false=jpeg 压缩（缺省）
  eqm5_camera::PublisherQos qos;
  long long stamp_offset_ns = 0;  ///< 已合成好的时间戳补偿（resolve_stamp_offset_ns 结果）
};

class CCameraMgr
{
public:
  CCameraMgr(
    rclcpp::Node::SharedPtr node, int dw_pipe_id, int dw_video_index, int dw_width, int dw_height,
    int dw_fps, int format, int dw_cam_idx, const CameraChainConfig & cfg);
  ~CCameraMgr();

  bool Init();   // 创建/初始化采集与发布句柄
  void Start();  // 开始采集（发布随之启动）

  /* 相机接收图像回调：透传 CPU 指针与 DMA-BUF fd（非 DMA 或未启用硬件路径时为 -1） */
  static void callbackImage(
    int n_chan, struct timespec st_time, int n_width, int n_height,
    unsigned char * p_data, int n_datalen, int n_dmabuff_fd, void * p_user_data);

private:
  bool creatHandle();   // 创建采集与发布句柄
  bool initHandle();    // 初始化句柄
  void setCamPublish(); // 设置相机图片发布回调函数

  rclcpp::Node::SharedPtr node_;
  CV4l2Cam * m_pCameraBase = nullptr;  // 采集实例
  uint32_t m_dwHeight = 0;
  uint32_t m_dwWidth = 0;
  int m_nChan = 0;      // pipeid
  int m_nFps = 0;
  int m_nCamIdx = -1;   // 相机序号（配置全部端口升序排名，0 起；-1 退回用管道号）
  int m_dwFormat = 0;
  int m_dwVideoIndex = 0;
  long m_llFrame = 0;
  long m_oldllTimestamp = 0;
  long m_llTimestamp = 0;

  CameraChainConfig cfg_;
  CMgrCameraJpegEnc * m_pCamerajpeg = nullptr;  // jpeg 链（use_raw=false 时创建）
  CMgrCameraRaw * m_pCameraraw = nullptr;       // raw 链（use_raw=true 时创建）
};
