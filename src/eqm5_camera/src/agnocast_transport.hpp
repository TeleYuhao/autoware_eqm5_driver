#pragma once
/*
 * 传输工厂：DDS（缺省）/ agnocast 双路径，mgr 层经 IImagePub 抽象消费。
 *
 * 双轴开关（与上游 autoware_agnocast_wrapper 口径一致）：
 *   编译期：EQM5_AGNOCAST=1（CMake option；定义 EQM5_AGNOCAST_ENABLED 并
 *           find autoware_agnocast_wrapper）——决定二进制里有没有 agnocast 路径
 *   运行期：环境变量 ENABLE_AGNOCAST=1（逐节点读定）——决定本节点用哪条路径
 *   门控关/环境未设 → 恒走 DDS，行为与历史逐位一致
 *
 * camera_info 恒走 DDS（~1KB 小消息，A2R 桥使 agnocast 话题对 DDS 订阅者可见，
 * DDS 话题对 agnocast 订阅者经 R2A 桥可见——不做双路复刻）。
 *
 * ⚠ 上车核对清单（本机无 wrapper 源码，两处签名以车端
 *   autoware_core/common/autoware_agnocast_wrapper/README.md 为准，见
 *   docs/容器化与agnocast车测指南.md §6）：
 *   ① agnocast.hpp 的包含路径（agnocast 包 or wrapper 导出）
 *   ② agnocast::create_publisher / borrow_loaned_message 的签名与本文件
 *      use_agnocast_impl() 内三行的匹配（不一致时只需改这一个函数）
 */
#include <cstdlib>
#include <memory>
#include <string>

#include "camera_publish.h"
#include "image_publisher_base.h"

#if defined(EQM5_AGNOCAST_ENABLED)
#include "agnocast/agnocast.hpp"  // ⚠ 核对①：包含路径以车端 wrapper/agnocast 包导出为准

namespace eqm5_camera
{
namespace agno_detail
{

/// agnocast 适配器：把"借 loaned 消息→填充→发布"收进 IImagePub 接口
template <typename MsgT>
class AgnocastPub final : public IImagePub
{
public:
  AgnocastPub(const std::string & topic, const PublisherQos & qos)
  {
    pub_ = agnocast::create_publisher<MsgT>(topic, qos.to_qos());  // ⚠ 核对②：签名
  }

  bool Publisher(struct timespec st_time, const unsigned char * data, int data_len) override
  {
    auto loaned = pub_->borrow_loaned_message();  // ⚠ 核对②：借出语义
    if (!loaned) {
      return false;  // SHM 池耗尽：与帧池满同策略，丢本帧
    }
    fill(*loaned, st_time, data, data_len);
    pub_->publish(std::move(loaned));
    return true;
  }

protected:
  virtual void fill(MsgT & msg, struct timespec st_time, const unsigned char * data,
    int data_len) const = 0;
  typename agnocast::Publisher<MsgT>::SharedPtr pub_;
};

class AgnocastRawPub final : public AgnocastPub<sensor_msgs::msg::Image>
{
public:
  AgnocastRawPub(const std::string & topic, int cam_idx, int width, int height,
    const PublisherQos & qos, long long stamp_offset_ns)
  : AgnocastPub<sensor_msgs::msg::Image>(topic, qos),
    width_(width), height_(height), offset_ns_(stamp_offset_ns)
  {
    frame_id_ = eqm5_camera::frame_id(cam_idx);
  }

protected:
  void fill(sensor_msgs::msg::Image & msg, struct timespec st_time,
    const unsigned char * data, int data_len) const override
  {
    st_time = apply_stamp_offset(st_time, offset_ns_);
    msg.header.stamp.sec = st_time.tv_sec;
    msg.header.stamp.nanosec = st_time.tv_nsec;
    msg.header.frame_id = frame_id_;
    msg.height = static_cast<uint32_t>(height_);
    msg.width = static_cast<uint32_t>(width_);
    msg.encoding = "rgb8";
    msg.is_bigendian = false;
    msg.step = static_cast<uint32_t>(width_) * 3;
    msg.data.resize(static_cast<size_t>(data_len));
    std::memcpy(msg.data.data(), data, msg.data.size());
  }

private:
  std::string frame_id_;
  int width_ = 0;
  int height_ = 0;
  long long offset_ns_ = 0;
};

class AgnocastCompressedPub final : public AgnocastPub<sensor_msgs::msg::CompressedImage>
{
public:
  AgnocastCompressedPub(const std::string & topic, int cam_idx, long long stamp_offset_ns)
  : AgnocastPub<sensor_msgs::msg::CompressedImage>(topic, PublisherQos{}), offset_ns_(stamp_offset_ns)
  {
    frame_id_ = eqm5_camera::frame_id(cam_idx);
    (void)cam_idx;
  }

protected:
  void fill(sensor_msgs::msg::CompressedImage & msg, struct timespec st_time,
    const unsigned char * data, int data_len) const override
  {
    st_time = apply_stamp_offset(st_time, offset_ns_);
    msg.header.stamp.sec = st_time.tv_sec;
    msg.header.stamp.nanosec = st_time.tv_nsec;
    msg.header.frame_id = frame_id_;
    msg.format = "jpeg";
    msg.data.resize(static_cast<size_t>(data_len));
    std::memcpy(msg.data.data(), data, msg.data.size());
  }

private:
  std::string frame_id_;
  long long offset_ns_ = 0;
};

}  // namespace agno_detail
#endif  // EQM5_AGNOCAST_ENABLED

namespace eqm5_camera
{

/// 本节点是否走 agnocast：编译门控开 且 运行环境 ENABLE_AGNOCAST=1
inline bool agnocast_runtime_enabled()
{
#if defined(EQM5_AGNOCAST_ENABLED)
  const char * env = ::getenv("ENABLE_AGNOCAST");
  return env != nullptr && env[0] == '1';
#else
  return false;
#endif
}

/// raw 链发布器工厂：DDS / agnocast 二选一
inline std::shared_ptr<IImagePub> make_raw_publisher(
  rclcpp::Node::SharedPtr node, const std::string & topic, int cam_idx,
  int width, int height, const PublisherQos & qos, long long stamp_offset_ns)
{
#if defined(EQM5_AGNOCAST_ENABLED)
  if (agnocast_runtime_enabled()) {
    return std::make_shared<agno_detail::AgnocastRawPub>(
      topic, cam_idx, width, height, qos, stamp_offset_ns);
  }
#else
  (void)cam_idx;
#endif
  return std::make_shared<RawImagePublisher>(node, topic, cam_idx, width, height, qos,
    stamp_offset_ns);
}

/// 压缩链发布器工厂：DDS / agnocast 二选一
inline std::shared_ptr<IImagePub> make_compressed_publisher(
  rclcpp::Node::SharedPtr node, const std::string & topic, int cam_idx,
  int width, int height, const PublisherQos & qos, long long stamp_offset_ns)
{
#if defined(EQM5_AGNOCAST_ENABLED)
  if (agnocast_runtime_enabled()) {
    return std::make_shared<agno_detail::AgnocastCompressedPub>(topic, cam_idx, stamp_offset_ns);
  }
#else
  (void)cam_idx;
  (void)width;
  (void)height;
#endif
  return std::make_shared<CompressedImagePublisher>(node, topic, cam_idx, width, height, qos,
    stamp_offset_ns);
}

}  // namespace eqm5_camera
