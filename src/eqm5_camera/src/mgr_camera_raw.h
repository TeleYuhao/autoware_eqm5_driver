#pragma once
/*
 * raw 图像发布管理器（Autoware 直喂链路）。
 *
 * 与 CMgrCameraJpegEnc 平行的发布链：
 * - 硬件路径（Orin VIC）：采集回调在 FrameGate 放行且帧池有空闲槽时，同步调用
 *   VIC（NvBufSurf::NvTransform）将采集 DMA-BUF 转为预分配池内硬件表面，
 *   随即返回让 v4l2cam 立即归还 V4L2 双缓冲；优先直出 24-bit RGB，若平台
 *   不支持则初始化期自动降级为 VIC 转 BGRA + 发布线程 ARGBToRAW（4→3 字节
 *   剥离），始终守住消费端 rgb8 契约。
 * - CPU 回退路径：若 VIC 探测整体失败或输入无 DMA-BUF，回退至采集线程
 *   YUY2→I420 + 发布线程 I420→rgb8（两步 libyuv）。
 *
 * 帧池深度 2：发布线程偶发滞后时丢采集侧新帧（保住已入队帧的时序，不反压
 * V4L2 双缓冲），端到端延迟上限 ≈ 2 个采集周期。
 */
#include <atomic>
#include <cstddef>
#include <ctime>
#include <memory>
#include <thread>
#include <vector>

#include "agnocast_transport.hpp"
#include "camera_publish.h"
#include "eqm5_camera/frame_gate.hpp"
#include "eqm5_camera/frame_pool.hpp"
#include "eqm5_camera/raw_vic_pipeline.hpp"

class CMgrCameraRaw
{
public:
  CMgrCameraRaw(
    rclcpp::Node::SharedPtr node, int dw_chan, int dw_width, int dw_height, int dw_fps_cap,
    int dw_cam_idx, const eqm5_camera::PublisherQos & qos, long long stamp_offset_ns);
  ~CMgrCameraRaw();

  bool Init();     // 探测 VIC 能力、分配帧池、启动发布线程
  bool Release();  // 先停池与发布线程，再销毁硬件表面与发布者

  /// 当前是否已启用 VIC 硬件转换（供上层在 V4L2 Init 前决定 SetSkipCpuMap）
  bool UsesHardwareVic() const noexcept
  {
    return eqm5_camera::uses_hardware_vic(m_convertMode);
  }

  /// 当前激活的转换模式（VicRgb / VicBgra / CpuFallback）
  eqm5_camera::RawConvertMode ConvertMode() const noexcept { return m_convertMode; }

  /* 采集回调线程调用：限流后入池（VIC DMA-BUF 直转或 CPU YUY2→I420 回退），池满丢帧不反压 */
  bool Save(
    int n_chan, struct timespec st_time, int n_width, int n_height,
    unsigned char * p_data, int n_datalen, int dmabuff_fd = -1);

private:
  void PubRoutine();  // 发布线程主体：出队 → 映射/剥离/转换 → 直填发布 rgb8
  bool configureVicSession();
  bool allocAndProbeVicPool(int probe_src_fd, int color_format);
  void destroyVicPool();

  static constexpr std::size_t kRawPoolSlots = 2;

  rclcpp::Node::SharedPtr node_;
  int m_dwChan = 0;
  int m_dwWidth = 0;
  int m_dwHeight = 0;
  int m_nCamIdx = -1;
  eqm5_camera::PublisherQos qos_;      ///< 发布 QoS（节点参数合成）
  long long stamp_offset_ns_ = 0;      ///< 时间戳补偿（节点参数合成）
  FrameGate m_FrameGate;  ///< 发布帧率上限（fps，<=0 不限流），丢掉的帧不做拷贝/转换

  eqm5_camera::RawConvertMode m_convertMode = eqm5_camera::RawConvertMode::CpuFallback;

  struct RawSlot
  {
    int dmabuf_fd = -1;              ///< VIC 输出硬件表面 DMA-BUF fd（CpuFallback 为 -1）
    bool from_vic = false;           ///< 本帧是否经 VIC 写入（支持单帧 CPU 指针回退）
    std::vector<unsigned char> yuv;  ///< CPU 回退缓冲（I420：w*h*3/2）
    struct timespec ts {};
  };
  std::vector<RawSlot> m_pool;                    ///< 预分配帧池（固定 2 槽，采集线程内不做分配）
  std::unique_ptr<eqm5_camera::FramePool> m_poolSync;  ///< 有界槽位调度与停止原语
  std::atomic<bool> m_bRun{false};
  std::thread m_thread;
  std::shared_ptr<eqm5_camera::IImagePub> m_pPublisher;  ///< DDS/agnocast 经工厂二选一
};
