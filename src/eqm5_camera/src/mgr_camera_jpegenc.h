#pragma once
/*
 * JPEG 压缩链：SDK 硬件编码器（JPEGENC）+ compressed 话题发布。
 *
 * 时间戳传递机制（自旧 ros2_demo 迁移，口径不变）：Save() 成功送编码一帧后
 * 把该帧时间戳压入 FIFO 队列，编码完成回调按同序弹出——旧版借"文件名字符串
 * + sscanf"传同一个值，这里直接存 timespec，语义完全等价、去掉字符串解析。
 * SDK 本身支持 JPEGENC_MODE_MEMORY 内存回调，但文件名队列无磁盘 IO、行为已
 * 实车验证，内存模式改造记后续票（不改变现网行为优先）。
 */
#include <mutex>
#include <queue>
#include <string>

#include "agnocast_transport.hpp"
#include "camera_publish.h"
#include "frame_gate.hpp"
#include "jpeg_encode_api.h"
#include "vin_log.h"

class CMgrCameraJpegEnc
{
public:
  CMgrCameraJpegEnc(
    rclcpp::Node::SharedPtr node, int dw_chan, int dw_width, int dw_height, int dw_quality,
    int dw_fps_cap, int dw_cam_idx, const eqm5_camera::PublisherQos & qos,
    long long stamp_offset_ns);
  ~CMgrCameraJpegEnc();

  bool Init();     // 分配 YUV 缓冲、创建编码器句柄、建发布者
  bool Release();  // 销毁编码器句柄

  /*
   * 采集回调线程调用：限流后 YUY2→I420 送硬件编码。
   * dw_fps_cap <= 0 不限流；被限流丢弃的帧不做转换与编码（省 CPU）。
   */
  bool Save(
    int n_chan, struct timespec st_time, int n_width, int n_height,
    unsigned char * p_data, int n_datalen);

  friend void CALLBACK JpegEncCallBack(unsigned char * data, int datalen, void * userdata);

private:
  bool createHandle();
  bool destroyHandle();

  rclcpp::Node::SharedPtr node_;
  int m_dwChan = 0;
  int m_dwWidth = 0;
  int m_dwHeight = 0;
  int m_dwQuality = 75;
  int m_nCamIdx = -1;        ///< 相机序号（配置全部端口升序排名，0 起；-1 退回用通道号）
  void * m_pEncHandle = nullptr;
  std::queue<struct timespec> m_qFrameTs;  ///< 已送编码帧的时间戳（与编码回调同序弹出）
  std::mutex m_mutex;
  unsigned char * m_pYuv = nullptr;
  FrameGate m_FrameGate;     ///< 发布帧率限流（<=0 不限流），丢掉的帧不做转换/编码
  std::shared_ptr<eqm5_camera::IImagePub> m_pPublisher;  ///< DDS/agnocast 经工厂二选一
};
