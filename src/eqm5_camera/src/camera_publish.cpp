#include "camera_publish.h"

#include <cstring>

#include "eqm5_camera/camera_intrinsics.h"
#include "eqm5_camera/camera_naming.h"
#include "eqm5_camera/stamp_offset.h"

namespace eqm5_camera
{

namespace
{

/*
 * camera_info 构建与发布者创建（压缩/raw 两链共用）。
 * k/r 是定长数组（不能用 assign），d 是 vector；p 留空（未矫正图，
 * 消费方按 K/D 投影，Autoware 侧配 point_project_to_unrectified_image=true）。
 * 返回 false 表示 camera_info 禁用（内参超表/话题名畸形），图像链不受影响。
 */
bool setup_camera_info(
  const rclcpp::Node::SharedPtr & node, int cam_idx, const std::string & info_topic,
  int width, int height, const PublisherQos & qos,
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr & info_pub,
  sensor_msgs::msg::CameraInfo & info, std::string & frame_id, const char * chain_tag)
{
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

}  // namespace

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

bool CompressedImagePublisher::Publisher(
  struct timespec st_time, const unsigned char * data, int data_len)
{
  if (data == nullptr || data_len <= 0) {
    return false;
  }

  // 时间戳常数补偿（stamp_offset.h；缺省 0 不改变行为）
  st_time = apply_stamp_offset(st_time, offset_ns_);

  sensor_msgs::msg::CompressedImage msg;
  msg.header.stamp.sec = st_time.tv_sec;        // 设备采集时间
  msg.header.stamp.nanosec = st_time.tv_nsec;
  msg.header.frame_id = frame_id_;              // camera_0N_optical_link
  msg.format = "jpeg";
  msg.data.resize(static_cast<size_t>(data_len));
  std::memcpy(msg.data.data(), data, msg.data.size());

  // camera_info 与图像同一时间戳，先发 info 后发 image
  if (info_pub_) {
    info_.header.stamp = msg.header.stamp;
    info_pub_->publish(info_);
  }
  pub_->publish(msg);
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

bool RawImagePublisher::Publisher(
  struct timespec st_time, const unsigned char * data, int data_len)
{
  if (data == nullptr || data_len <= 0) {
    return false;
  }

  st_time = apply_stamp_offset(st_time, offset_ns_);

  sensor_msgs::msg::Image msg;
  msg.header.stamp.sec = st_time.tv_sec;
  msg.header.stamp.nanosec = st_time.tv_nsec;
  msg.header.frame_id = frame_id_;
  msg.height = static_cast<uint32_t>(height_);
  msg.width = static_cast<uint32_t>(width_);
  msg.encoding = "rgb8";              // 与现解压链喂给模型的编码一致，消费端零改动
  msg.is_bigendian = false;
  msg.step = static_cast<uint32_t>(width_) * 3;
  msg.data.resize(static_cast<size_t>(data_len));
  std::memcpy(msg.data.data(), data, msg.data.size());

  if (info_pub_) {
    info_.header.stamp = msg.header.stamp;
    info_pub_->publish(info_);
  }
  pub_->publish(msg);
  return true;
}

}  // namespace eqm5_camera
