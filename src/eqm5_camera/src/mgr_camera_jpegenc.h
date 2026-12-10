#pragma once
/*
 * JPEG 压缩链：SDK 硬件编码器（JPEGENC）+ compressed 话题发布。
 *
 * 线程模型（票 27 解耦改造）：采集回调只做限流 + YUY2→I420 转换入帧池
 * （有界，无编码器依赖），送编码移到独立编码线程——V4L2 仅 2 块 DMA
 * 缓冲，JPEGENC_InputData 在编码器忙时可阻塞，留在采集线程会反压 VI
 * overrun 静默停帧。
 * 帧池满丢本帧，与 raw 链同款语义（保时序、延迟不发散）。
 *
 * 时间戳传递机制（自旧 ros2_demo 迁移，口径不变）：编码线程成功送编码
 * 一帧后把该帧时间戳压入 FIFO 队列，编码完成回调按同序弹出——旧版借
 * "文件名字符串 + sscanf"传同一个值，这里直接存 timespec，语义等价。
 */
#include <mutex>
#include <queue>
#include <string>
#include <thread>
#include <vector>

#include "agnocast_transport.hpp"
#include "camera_publish.h"
#include "frame_gate.hpp"
#include "frame_pool.hpp"
#include "jpeg_encode_api.h"
#include "vin_log.h"

class NvJPEGEncoder;  // JetPack Multimedia API 硬件编码器前向声明

class CMgrCameraJpegEnc
{
public:
  CMgrCameraJpegEnc(
    rclcpp::Node::SharedPtr node, int dw_chan, int dw_width, int dw_height, int dw_quality,
    int dw_fps_cap, int dw_cam_idx, const eqm5_camera::PublisherQos & qos,
    long long stamp_offset_ns);
  ~CMgrCameraJpegEnc();

  bool Init();     // 分配帧池、创建编码器句柄、建发布者、启动编码线程
  bool Release();  // 停编码线程 + 销毁编码器句柄（幂等）
  bool UsesHwDmabuf() const noexcept { return m_bHwEnabled; }

  /*
   * 采集回调线程调用：
   *   - HW 路径（EQM5_HAS_JETSON_MMAPI）：限流后同步 VIC（dmabuff_fd → YUV420 硬件槽）并入池即返回；
   *   - 回退路径：限流后 YUY2→I420 转换入帧池即返回。
   * 送编码由编码线程异步完成；dw_fps_cap <= 0 不限流。
   */
  bool Save(
    int n_chan, struct timespec st_time, int n_width, int n_height,
    unsigned char * p_data, int n_datalen, int dmabuff_fd = -1);

  friend void CALLBACK JpegEncCallBack(unsigned char * data, int datalen, void * userdata);

private:
  bool createHandle();
  bool destroyHandle();
  void EncRoutine();  // 编码线程主体：出队 → 送编码 → 发布/ts 入 FIFO → 还槽
  void shutdown();    // 停帧池 → join 编码线程 → 销毁句柄（幂等）

  static constexpr int kSlotCount = 3;  ///< 帧池槽位：比 V4L2 双缓冲多 1 容忍编码抖动

  /// 帧池槽位：回退路径用 CPU I420 缓冲；HW 路径用 YUV420 DMA-BUF fd（与时间戳捆绑）
  struct JpegSlot
  {
    std::vector<unsigned char> yuv;
    int dmabuf_fd = -1;
    struct timespec ts {};
  };

  rclcpp::Node::SharedPtr node_;
  int m_dwChan = 0;
  int m_dwWidth = 0;
  int m_dwHeight = 0;
  int m_dwQuality = 75;
  int m_nCamIdx = -1;        ///< 相机序号（配置全部端口升序排名，0 起；-1 退回用管道号）
  void * m_pEncHandle = nullptr;
  NvJPEGEncoder * m_pJpegEnc = nullptr;
  unsigned char * m_pOutBuf = nullptr;
  unsigned long m_outBufCap = 0;
  bool m_bHwEnabled = false;
  std::queue<struct timespec> m_qFrameTs;  ///< 回退路径：已送编码帧的时间戳（与编码回调同序弹出）
  std::mutex m_mutex;                      ///< 回退路径：横跨 InputData+入队持有
  eqm5_camera::FramePool m_pool{kSlotCount};
  std::vector<JpegSlot> m_slots;
  std::thread m_encThread;
  long m_nDropped = 0;       ///< 池满丢帧计数（限频日志用）
  FrameGate m_FrameGate;     ///< 发布帧率限流（<=0 不限流），丢掉的帧不做转换/编码
  std::shared_ptr<eqm5_camera::IImagePub> m_pPublisher;  ///< DDS/agnocast 经工厂二选一
};
