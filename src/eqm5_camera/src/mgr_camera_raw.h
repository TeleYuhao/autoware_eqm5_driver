#pragma once
/*
 * raw 图像发布管理器（Autoware 直喂链路）。
 *
 * 与 CMgrCameraJpegEnc 平行的发布链：采集回调线程里只做 YUY2→I420 拷贝
 * （与 jpeg 链的 Save 同量级的采集线程成本），I420→rgb8 转换与 DDS 发布
 * 在独立发布线程完成——eqm5_cam_v4l2 的实测记录：采集线程内做重转换+发布会
 * 拖垮 tegra VI 后静默停帧（driver_dev_20261012/src/eqm5_cam_v4l2/
 * src/cam_v4l2_node.cpp:194-196）；4MB 级 raw 帧远比 JPEG 易触发，
 * 发布绝不能留在采集回调里。
 *
 * 帧池深度 2：发布线程偶发滞后时丢采集侧新帧（保住已入队帧的时序），
 * 端到端延迟上限 ≈ 2 个采集周期。
 *
 * 转换链 YUY2→I420→rgb8 两步（libyuv 无 YUY2→RGB24 直达函数；ARGB 内存序
 * 为 BGRA 不能直接当 rgb8）——与旧版逐位一致，I420ToRAW 输出内存序 R,G,B。
 */
#include <atomic>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "agnocast_transport.hpp"
#include "camera_publish.h"
#include "frame_gate.hpp"

class CMgrCameraRaw
{
public:
  CMgrCameraRaw(
    rclcpp::Node::SharedPtr node, int dw_chan, int dw_width, int dw_height, int dw_fps_cap,
    int dw_cam_idx, const eqm5_camera::PublisherQos & qos, long long stamp_offset_ns);
  ~CMgrCameraRaw();

  bool Init();     // 分配帧池、启动发布线程
  bool Release();  // 停发布线程并释放

  /* 采集回调线程调用：限流后 YUY2→I420 拷入帧池，入队待发布 */
  bool Save(
    int n_chan, struct timespec st_time, int n_width, int n_height,
    unsigned char * p_data, int n_datalen);

private:
  void PubRoutine();  // 发布线程主体：出队 → I420→rgb8 → 发布

  rclcpp::Node::SharedPtr node_;
  int m_dwChan = 0;
  int m_dwWidth = 0;
  int m_dwHeight = 0;
  int m_nCamIdx = -1;
  eqm5_camera::PublisherQos qos_;      ///< 发布 QoS（节点参数合成）
  long long stamp_offset_ns_ = 0;      ///< 时间戳补偿（节点参数合成）
  FrameGate m_FrameGate;  ///< 发布帧率上限（fps，<=0 不限流），丢掉的帧不做拷贝/转换

  struct RawSlot
  {
    std::vector<unsigned char> yuv;  ///< I420 数据（w*h*3/2）
    struct timespec ts;
  };
  std::vector<RawSlot> m_pool;    ///< 预分配帧池（固定 2 槽，采集线程内不做内存分配）
  std::deque<int> m_qReady;       ///< 待发布槽位索引
  std::vector<int> m_qFree;       ///< 空闲槽位索引
  std::vector<unsigned char> m_pRgb;  ///< 发布线程的 rgb8 输出缓冲（w*h*3）
  std::mutex m_mutex;
  std::condition_variable m_cv;
  std::atomic<bool> m_bRun{false};
  std::thread m_thread;
  std::shared_ptr<eqm5_camera::IImagePub> m_pPublisher;  ///< DDS/agnocast 经工厂二选一
};
