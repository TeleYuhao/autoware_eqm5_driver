#pragma once
/*
 * 图像发布器（compressed / raw 两链）。
 *
 * 与旧 ros2_demo 的差异：发布器不再是独立 rclcpp::Node（旧设计 7 路各挂一个
 * Node 是为防节点重名互顶，单节点化后消失），统一挂在 tztek_camera_node 上。
 * camera_info 与图像同一时间戳、先发 info 后发图；内参表见 include/eqm5_camera/
 * camera_intrinsics.h（pipeid↔camera_0N 映射未实证，上车须遮挡验证）。
 */
#include <ctime>
#include <memory>
#include <string>

#include "image_publisher_base.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/camera_info.hpp"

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

/// 压缩链发布器：<base>/image/compressed + <base>/camera_info
class CompressedImagePublisher : public IImagePub
{
public:
  /// @param topic 压缩链话题（compressed_topic() 产出）；camera_info 话题由它剥两段派生
  /// @param stamp_offset_ns 已合成好的时间戳补偿（resolve_stamp_offset_ns 的结果）
  CompressedImagePublisher(
    rclcpp::Node::SharedPtr node, const std::string & topic, int cam_idx,
    int width, int height, const PublisherQos & qos, long long stamp_offset_ns);

  bool Publisher(struct timespec st_time, const unsigned char * data, int data_len) override;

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

  bool Publisher(struct timespec st_time, const unsigned char * data, int data_len) override;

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
