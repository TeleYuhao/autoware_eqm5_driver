#pragma once
/*
 * 图像发布器（compressed / raw 两链）。
 *
 * 与旧 ros2_demo 的差异：发布器不再是独立 rclcpp::Node（旧设计 7 路各挂一个
 * Node 是为防节点重名互顶，单节点化后消失），统一挂在 tztek_camera_node 上。
 * camera_info 与图像同一时间戳、先发 info 后发图；内参表见 include/eqm5_camera/
 * camera_intrinsics.h。
 * DDS 路径通过 std::unique_ptr 构造并移动发布最终消息，消除栈消息拷贝。
 */
#include <cstddef>
#include <ctime>
#include <memory>
#include <string>

#include "eqm5_camera/stamp_offset.h"
#include "image_publisher_base.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace eqm5_camera
{

/// 发布 QoS（缺省与旧版一致：reliable + depth 2；参数 qos_reliable/qos_depth 可切）
struct PublisherQos
{
  bool reliable{true};
  int depth{2};

  rclcpp::QoS to_qos() const
  {
    rclcpp::QoS qos{rclcpp::KeepLast(depth)};  // 花括号防 most vexing parse
    if (reliable) {
      qos.reliable();
    } else {
      qos.best_effort();
    }
    return qos;
  }
};

/// camera_info 构建与 DDS 发布者创建（DDS 与 agnocast 路径共用）
bool setup_camera_info(
  const rclcpp::Node::SharedPtr & node, int cam_idx, const std::string & info_topic,
  int width, int height, const PublisherQos & qos,
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr & info_pub,
  sensor_msgs::msg::CameraInfo & info, std::string & frame_id, const char * chain_tag);

/// 填充 CompressedImage 元数据（不含 data 载荷）
void populate_compressed_image_metadata(
  sensor_msgs::msg::CompressedImage & msg, struct timespec st_time, const std::string & frame_id);

/// 填充 raw rgb8 Image 元数据（不含 data 载荷）
void populate_raw_image_metadata(
  sensor_msgs::msg::Image & msg, struct timespec st_time, const std::string & frame_id,
  int width, int height);

/// DDS / agnocast 共用直写发布编排：校验入参 → 分配/借出消息 → 时间戳补偿 →
/// 填充元数据 → data.resize(alloc_bytes) + fill_fn 直写 → 按实际字节收缩 →
/// 1:1 同戳发送 DDS camera_info → 移动发布图像（防分配或写入失败产生孤儿 info）
template <typename AllocFn, typename MetaFn, typename PublishFn>
inline bool publish_direct_with_info(
  struct timespec st_time, std::size_t alloc_bytes, const IImagePub::FillFn & fill_fn,
  long long offset_ns,
  const rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr & info_pub,
  sensor_msgs::msg::CameraInfo & info,
  AllocFn && alloc_fn, MetaFn && meta_fn, PublishFn && publish_fn)
{
  if (alloc_bytes == 0 || !fill_fn) {
    return false;
  }
  auto msg = alloc_fn();
  if (!msg) {
    return false;
  }

  // 时间戳常数补偿（stamp_offset.h；缺省 0 不改变行为）
  st_time = apply_stamp_offset(st_time, offset_ns);
  meta_fn(*msg, st_time);
  msg->data.resize(alloc_bytes);
  const int written = fill_fn(msg->data.data(), alloc_bytes);
  if (written <= 0 || static_cast<std::size_t>(written) > alloc_bytes) {
    return false;
  }
  if (static_cast<std::size_t>(written) != alloc_bytes) {
    msg->data.resize(static_cast<std::size_t>(written));
  }

  // camera_info 与图像同一时间戳，先发 info 后移动发布 image
  if (info_pub) {
    info.header.stamp = msg->header.stamp;
    info_pub->publish(info);
  }
  publish_fn(std::move(msg));
  return true;
}

/// 压缩链发布器：<base>/image/compressed + <base>/camera_info
class CompressedImagePublisher : public IImagePub
{
public:
  /// @param topic 压缩链话题（compressed_topic() 产出）；camera_info 话题由它剥两段派生
  /// @param stamp_offset_ns 已合成好的时间戳补偿（resolve_stamp_offset_ns 的结果）
  CompressedImagePublisher(
    rclcpp::Node::SharedPtr node, const std::string & topic, int cam_idx,
    int width, int height, const PublisherQos & qos, long long stamp_offset_ns);

  bool PublishDirect(
    struct timespec st_time, std::size_t alloc_bytes, const FillFn & fill_fn) override;

private:
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_pub_;  ///< 内参超表/话题畸形时为空
  sensor_msgs::msg::CameraInfo info_;
  std::string frame_id_;
  long long offset_ns_ = 0;
};

/// raw 链发布器：<base>/image_raw（rgb8）+ <base>/camera_info
class RawImagePublisher : public IImagePub
{
public:
  /// @param topic raw 链话题（raw_topic() 产出）；camera_info 话题由它剥一段派生
  /// @param stamp_offset_ns 已合成好的时间戳补偿（resolve_stamp_offset_ns 的结果）
  RawImagePublisher(
    rclcpp::Node::SharedPtr node, const std::string & topic, int cam_idx,
    int width, int height, const PublisherQos & qos, long long stamp_offset_ns);

  bool PublishDirect(
    struct timespec st_time, std::size_t alloc_bytes, const FillFn & fill_fn) override;

private:
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_pub_;  ///< 内参超表/话题畸形时为空
  sensor_msgs::msg::CameraInfo info_;
  std::string frame_id_;
  int width_ = 0;
  int height_ = 0;
  long long offset_ns_ = 0;
};

}  // namespace eqm5_camera
