#include "camera_publish.h"

#include <utility>

#include "eqm5_camera/camera_intrinsics.h"
#include "eqm5_camera/camera_naming.h"
#include "eqm5_camera/stamp_offset.h"

namespace eqm5_camera
{

bool setup_camera_info(
  const rclcpp::Node::SharedPtr & node, int cam_idx, const std::string & info_topic,
  int width, int height, const PublisherQos & qos,
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr & info_pub,
  sensor_msgs::msg::CameraInfo & info, std::string & frame_id, const char * chain_tag)
{
  if (!node) {
    return false;
  }
  if (cam_idx < 0 ||
      cam_idx >= static_cast<int>(sizeof(g_CamIntrinsics) / sizeof(g_CamIntrinsics[0])))
  {
    RCLCPP_WARN(node->get_logger(), "chan %d 超出内参表范围, camera_info 禁用", cam_idx);
    return false;
  }
  if (info_topic.empty()) {
    RCLCPP_WARN(node->get_logger(), "话题名畸形无法派生 camera_info 话题, camera_info 禁用");
    return false;
  }
  info_pub = node->create_publisher<sensor_msgs::msg::CameraInfo>(info_topic, qos.to_qos());

  const SCameraIntrinsics & in = g_CamIntrinsics[cam_idx];
  info.distortion_model = in.distortion_model;
  for (int i = 0; i < 9; ++i) {
    info.k[i] = in.K[i];
  }
  info.d.assign(in.D, in.D + in.nD);
  info.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  info.height = static_cast<uint32_t>(height);
  info.width = static_cast<uint32_t>(width);

  frame_id = eqm5_camera::frame_id(cam_idx);
  info.header.frame_id = frame_id;

  // 内参标定分辨率 vs 实际出流分辨率，不一致说明内参表配错了相机
  if (width != 1920 || height != 1080) {
    RCLCPP_WARN(node->get_logger(),
      "chan %d 内参按 1920x1080 标定, 实际出流 %dx%d, K 可能配错相机", cam_idx, width, height);
  }
  RCLCPP_INFO(node->get_logger(), "chan %d %s camera_info=%s model=%s fx=%.1f cx=%.1f frame_id=%s",
    cam_idx, chain_tag, info_topic.c_str(), in.distortion_model, in.K[0], in.K[2], frame_id.c_str());
  return true;
}

void populate_compressed_image_metadata(
  sensor_msgs::msg::CompressedImage & msg, struct timespec st_time, const std::string & frame_id)
{
  msg.header.stamp.sec = st_time.tv_sec;
  msg.header.stamp.nanosec = st_time.tv_nsec;
  msg.header.frame_id = frame_id;
  msg.format = "jpeg";
}

void populate_raw_image_metadata(
  sensor_msgs::msg::Image & msg, struct timespec st_time, const std::string & frame_id,
  int width, int height)
{
  msg.header.stamp.sec = st_time.tv_sec;
  msg.header.stamp.nanosec = st_time.tv_nsec;
  msg.header.frame_id = frame_id;
  msg.height = static_cast<uint32_t>(height);
  msg.width = static_cast<uint32_t>(width);
  msg.encoding = "rgb8";  // 与感知直喂契约一致，消费端零改动
  msg.is_bigendian = false;
  msg.step = static_cast<uint32_t>(width) * 3;
}

// ---------------------------------------------------------------- 压缩链

CompressedImagePublisher::CompressedImagePublisher(
  rclcpp::Node::SharedPtr node, const std::string & topic, int cam_idx,
  int width, int height, const PublisherQos & qos, long long stamp_offset_ns)
{
  offset_ns_ = stamp_offset_ns;
  frame_id_ = eqm5_camera::frame_id(cam_idx);  // 先于 camera_info 判定：info 被禁用时图像仍有正确 frame_id
  pub_ = node->create_publisher<sensor_msgs::msg::CompressedImage>(topic, qos.to_qos());
  setup_camera_info(node, cam_idx, derived_camera_info_topic(topic, 2),
    width, height, qos, info_pub_, info_, frame_id_, "compressed");
}

bool CompressedImagePublisher::PublishDirect(
  struct timespec st_time, std::size_t alloc_bytes, const FillFn & fill_fn)
{
  if (alloc_bytes == 0 || !fill_fn) {
    return false;
  }

  // 时间戳常数补偿（stamp_offset.h；缺省 0 不改变行为）
  st_time = apply_stamp_offset(st_time, offset_ns_);

  auto msg = std::make_unique<sensor_msgs::msg::CompressedImage>();
  populate_compressed_image_metadata(*msg, st_time, frame_id_);
  msg->data.resize(alloc_bytes);
  const int written = fill_fn(msg->data.data(), alloc_bytes);
  if (written <= 0 || static_cast<std::size_t>(written) > alloc_bytes) {
    return false;
  }
  if (static_cast<std::size_t>(written) != alloc_bytes) {
    msg->data.resize(static_cast<std::size_t>(written));
  }

  // camera_info 与图像同一时间戳，先发 info 后移动发布 image（unique_ptr 零额外拷贝）
  if (info_pub_) {
    info_.header.stamp = msg->header.stamp;
    info_pub_->publish(info_);
  }
  pub_->publish(std::move(msg));
  return true;
}

// ---------------------------------------------------------------- raw 链

RawImagePublisher::RawImagePublisher(
  rclcpp::Node::SharedPtr node, const std::string & topic, int cam_idx,
  int width, int height, const PublisherQos & qos, long long stamp_offset_ns)
: width_(width), height_(height)
{
  offset_ns_ = stamp_offset_ns;
  frame_id_ = eqm5_camera::frame_id(cam_idx);  // 先于 camera_info 判定：info 被禁用时图像仍有正确 frame_id
  pub_ = node->create_publisher<sensor_msgs::msg::Image>(topic, qos.to_qos());
  setup_camera_info(node, cam_idx, derived_camera_info_topic(topic, 1),
    width, height, qos, info_pub_, info_, frame_id_, "raw");
}

bool RawImagePublisher::PublishDirect(
  struct timespec st_time, std::size_t alloc_bytes, const FillFn & fill_fn)
{
  if (alloc_bytes == 0 || !fill_fn) {
    return false;
  }

  st_time = apply_stamp_offset(st_time, offset_ns_);

  auto msg = std::make_unique<sensor_msgs::msg::Image>();
  populate_raw_image_metadata(*msg, st_time, frame_id_, width_, height_);
  msg->data.resize(alloc_bytes);
  const int written = fill_fn(msg->data.data(), alloc_bytes);
  if (written <= 0 || static_cast<std::size_t>(written) > alloc_bytes) {
    return false;
  }
  if (static_cast<std::size_t>(written) != alloc_bytes) {
    msg->data.resize(static_cast<std::size_t>(written));
  }

  if (info_pub_) {
    info_.header.stamp = msg->header.stamp;
    info_pub_->publish(info_);
  }
  pub_->publish(std::move(msg));
  return true;
}

}  // namespace eqm5_camera
