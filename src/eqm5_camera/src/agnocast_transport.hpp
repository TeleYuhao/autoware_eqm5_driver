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
 * camera_info 恒走 DDS（~1KB 小消息，与图像 1:1 同戳发送，维持下游
 * message_filters 对齐契约；仅在 borrow_loaned_message 成功且写入有效后发送，
 * 防止 SHM 池耗尽丢帧时产生孤儿 camera_info）。
 */
#include <cstddef>
#include <cstdlib>
#include <memory>
#include <string>
#include <utility>

#include "camera_publish.h"
#include "eqm5_camera/camera_naming.h"
#include "eqm5_camera/stamp_offset.h"
#include "image_publisher_base.h"

#if defined(EQM5_AGNOCAST_ENABLED)
#include "agnocast/agnocast.hpp"

namespace eqm5_camera
{
namespace agno_detail
{

/// agnocast 适配器：把"借 loaned 消息 → 回调直写 → 同步发 DDS camera_info → 发布"收进 IImagePub 接口
template <typename MsgT>
class AgnocastPub : public IImagePub
{
public:
  AgnocastPub(
    rclcpp::Node::SharedPtr node, const std::string & topic, const std::string & info_topic,
    int cam_idx, int width, int height, const PublisherQos & qos, long long stamp_offset_ns,
    const char * chain_tag)
  : frame_id_(eqm5_camera::frame_id(cam_idx)), offset_ns_(stamp_offset_ns)
  {
    pub_ = agnocast::create_publisher<MsgT>(
      node.get(), topic, qos.to_qos(), agnocast::PublisherOptions{});
    setup_camera_info(
      node, cam_idx, info_topic, width, height, qos, info_pub_, info_, frame_id_, chain_tag);
  }

  bool PublishDirect(
    struct timespec st_time, std::size_t alloc_bytes, const FillFn & fill_fn) override
  {
    if (alloc_bytes == 0 || !fill_fn) {
      return false;
    }
    auto loaned = pub_->borrow_loaned_message();
    if (!loaned) {
      return false;  // SHM 池耗尽：与帧池满同策略，丢本帧（同时不发孤儿 camera_info）
    }

    st_time = apply_stamp_offset(st_time, offset_ns_);
    fill_metadata(*loaned, st_time);
    loaned->data.resize(alloc_bytes);
    const int written = fill_fn(loaned->data.data(), alloc_bytes);
    if (written <= 0 || static_cast<std::size_t>(written) > alloc_bytes) {
      return false;
    }
    if (static_cast<std::size_t>(written) != alloc_bytes) {
      loaned->data.resize(static_cast<std::size_t>(written));
    }

    // 1:1 同戳通过 DDS 发送 camera_info（先发 info 后发 image，对齐 DDS 路径时序）
    if (info_pub_) {
      info_.header.stamp = loaned->header.stamp;
      info_pub_->publish(info_);
    }
    pub_->publish(std::move(loaned));
    return true;
  }

protected:
  virtual void fill_metadata(MsgT & msg, struct timespec st_time) const = 0;

  typename agnocast::Publisher<MsgT>::SharedPtr pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_pub_;
  sensor_msgs::msg::CameraInfo info_;
  std::string frame_id_;
  long long offset_ns_ = 0;
};

class AgnocastRawPub final : public AgnocastPub<sensor_msgs::msg::Image>
{
public:
  AgnocastRawPub(
    rclcpp::Node::SharedPtr node, const std::string & topic, int cam_idx, int width, int height,
    const PublisherQos & qos, long long stamp_offset_ns)
  : AgnocastPub<sensor_msgs::msg::Image>(
      node, topic, derived_camera_info_topic(topic, 1), cam_idx, width, height, qos,
      stamp_offset_ns, "raw"),
    width_(width), height_(height)
  {
  }

protected:
  void fill_metadata(sensor_msgs::msg::Image & msg, struct timespec st_time) const override
  {
    populate_raw_image_metadata(msg, st_time, frame_id_, width_, height_);
  }

private:
  int width_ = 0;
  int height_ = 0;
};

class AgnocastCompressedPub final : public AgnocastPub<sensor_msgs::msg::CompressedImage>
{
public:
  AgnocastCompressedPub(
    rclcpp::Node::SharedPtr node, const std::string & topic, int cam_idx, int width, int height,
    const PublisherQos & qos, long long stamp_offset_ns)
  : AgnocastPub<sensor_msgs::msg::CompressedImage>(
      node, topic, derived_camera_info_topic(topic, 2), cam_idx, width, height, qos,
      stamp_offset_ns, "compressed")
  {
  }

protected:
  void fill_metadata(
    sensor_msgs::msg::CompressedImage & msg, struct timespec st_time) const override
  {
    populate_compressed_image_metadata(msg, st_time, frame_id_);
  }
};

}  // namespace agno_detail
}  // namespace eqm5_camera
#endif  // EQM5_AGNOCAST_ENABLED

namespace eqm5_camera
{

/// 本节点是否走 agnocast：编译门开 且 运行环境 ENABLE_AGNOCAST=1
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
      node, topic, cam_idx, width, height, qos, stamp_offset_ns);
  }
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
    return std::make_shared<agno_detail::AgnocastCompressedPub>(
      node, topic, cam_idx, width, height, qos, stamp_offset_ns);
  }
#endif
  return std::make_shared<CompressedImagePublisher>(node, topic, cam_idx, width, height, qos,
    stamp_offset_ns);
}

}  // namespace eqm5_camera
