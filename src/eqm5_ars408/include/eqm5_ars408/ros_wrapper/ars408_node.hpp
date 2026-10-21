// Copyright 2026 EQM5 driver development
//
// ROS2 节点：CAN/UDP 收包线程 -> Ars408Decoder -> 双发布。
//   ~/sensorradar   radar_msgs_humble/Sensorradar（原厂 PubMsg:245-290 语义，
//                   x=横向 y=纵向 原厂命名互换，兼容既有消费方）
//   ~/radar_objects autoware_sensing_msgs/RadarObjects（ROS x 前 y 左，
//                   供 autoware_radar_objects_adapter 直接消费）
//   ~/radar_info    RadarInfo（一次性，transient_local）
// 每周期完成发布一次 is_update 目标快照；换算见 radar_objects_conversion.hpp。

#ifndef EQM5_ARS408__ROS_WRAPPER__ARS408_NODE_HPP_
#define EQM5_ARS408__ROS_WRAPPER__ARS408_NODE_HPP_

#include <atomic>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "eqm5_ars408/decoder/ars408_decoder.hpp"
#include "eqm5_ars408/hw_interface/can_transport.hpp"
#include "rclcpp/rclcpp.hpp"
#include "radar_msgs_humble/msg/radarobject.hpp"
#include "radar_msgs_humble/msg/sensorradar.hpp"
#include "autoware_sensing_msgs/msg/radar_info.hpp"
#include "autoware_sensing_msgs/msg/radar_objects.hpp"

namespace eqm5_ars408
{

class Ars408Node : public rclcpp::Node
{
public:
  explicit Ars408Node(const rclcpp::NodeOptions & options);
  ~Ars408Node() override;

private:
  void spin_can();
  void publish_cycle();

  Ars408Decoder decoder_;
  std::unique_ptr<CanTransport> transport_;
  rclcpp::Publisher<radar_msgs_humble::msg::Sensorradar>::SharedPtr pub_;
  rclcpp::Publisher<autoware_sensing_msgs::msg::RadarObjects>::SharedPtr objects_pub_;
  rclcpp::Publisher<autoware_sensing_msgs::msg::RadarInfo>::SharedPtr info_pub_;
  std::string frame_id_;

  std::thread thread_;
  std::atomic<bool> stop_{false};
  std::atomic<std::uint64_t> rx_frames_{0};
  std::atomic<std::uint64_t> cycles_{0};
  std::atomic<std::uint64_t> objects_total_{0};
};

}  // namespace eqm5_ars408

#endif  // EQM5_ARS408__ROS_WRAPPER__ARS408_NODE_HPP_
