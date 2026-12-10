// Copyright 2026 yuhao
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef NEBULA_VANJEE__VANJEE_ROS_WRAPPER_HPP_
#define NEBULA_VANJEE__VANJEE_ROS_WRAPPER_HPP_

#include "vanjee_decoders/vanjee_driver.hpp"
#include "vanjee_hw_interfaces/vanjee_hw_interface.hpp"

#include <diagnostic_updater/diagnostic_updater.hpp>
#include <nebula_core_common/point_cloud.hpp>
#include <nebula_core_common/point_types.hpp>
#include <nebula_core_common/util/expected.hpp>
#include <nebula_core_ros/diagnostics/liveness_monitor.hpp>
#include <nebula_core_ros/diagnostics/rate_bound_status.hpp>
#include <nebula_core_ros/point_cloud_conversions.hpp>
#include <rclcpp/rclcpp.hpp>

#include <nebula_msgs/msg/nebula_packet.hpp>
#include <nebula_msgs/msg/nebula_packets.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float64.hpp>

#include "nebula_vanjee/vanjee_agnocast_transport.hpp"

#include <array>
#include <cstdint>
#include <cstring>
#include <memory>
#include <optional>
#include <string>
#include <variant>
#include <vector>

namespace nebula::ros
{

/// @brief 将点云元数据、字段描述与点字节直接写入目标 PointCloud2（零中间整云拷贝，兼容 Agnocast SHM 借用消息）
template <typename PointT>
inline void fill_point_cloud2(
  sensor_msgs::msg::PointCloud2 & msg, const drivers::PointCloud<PointT> & cloud,
  const rclcpp::Time & stamp, const std::string & frame_id)
{
  msg.header.stamp = stamp;
  msg.header.frame_id = frame_id;
  msg.height = 1;
  msg.width = static_cast<uint32_t>(cloud.size());

  const auto point_fields = PointT::fields();
  msg.fields.clear();
  msg.fields.reserve(point_fields.size());
  for (const auto & field : point_fields) {
    sensor_msgs::msg::PointField ros_field;
    ros_field.name = field.name;
    ros_field.offset = field.offset;
    ros_field.datatype = detail::to_ros_datatype(field.datatype);
    ros_field.count = field.count;
    msg.fields.push_back(std::move(ros_field));
  }

  msg.point_step = static_cast<uint32_t>(sizeof(PointT));
  msg.row_step = msg.point_step * msg.width;
  msg.is_bigendian = false;
  msg.is_dense = true;

  const size_t data_size = cloud.size() * sizeof(PointT);
  msg.data.resize(data_size);
  if (data_size > 0) {
    std::memcpy(msg.data.data(), cloud.data(), data_size);
  }
}

struct ConfigError
{
  enum class Code : uint8_t {
    PARAMETER_DECLARATION_FAILED,
    PARAMETER_VALIDATION_FAILED,
  };

  Code code;
  std::string message;
};

/// @brief Read and validate the Vanjee driver configuration from ROS parameters.
util::expected<drivers::VanjeeSensorConfiguration, ConfigError>
load_config_from_ros_parameters(
  rclcpp::Node & node, drivers::SensorModel model, std::string & frame_id,
  std::string & horizontal_angle_file, std::string & vertical_angle_file);

/// @brief Vendor-compatible point layout (POINT_TYPE=XYZIRT of the Vanjee
/// SDK): x/y/z/intensity FLOAT32, ring UINT16, timestamp FLOAT64.
/// @details The `timestamp` field carries the per-point offset in SECONDS
/// relative to the first point of the scan (the vendor's
/// use_offset_timestamp=true / ts_first_point=true mode, which the vehicle
/// deployment uses). This makes the cloud a drop-in replacement for the
/// vendor SDK output consumed by the existing Autoware preprocessing
/// pipeline (eqm5_pointcloud_adapter matches fields by name+datatype).
struct alignas(8) PointXYZIRT
{
  float x;
  float y;
  float z;
  float intensity;
  uint16_t ring;
  uint16_t padding_;
  double timestamp;

  using NebulaPointField = drivers::PointField;

  static std::array<NebulaPointField, 6> fields()
  {
    using DT = NebulaPointField::DataType;
    return {
      {{"x", offsetof(PointXYZIRT, x), DT::Float32, 1},
       {"y", offsetof(PointXYZIRT, y), DT::Float32, 1},
       {"z", offsetof(PointXYZIRT, z), DT::Float32, 1},
       {"intensity", offsetof(PointXYZIRT, intensity), DT::Float32, 1},
       {"ring", offsetof(PointXYZIRT, ring), DT::UInt16, 1},
       {"timestamp", offsetof(PointXYZIRT, timestamp), DT::Float64, 1}}};
  }
};

/// @brief ROS 2 wrapper for the Vanjee 750 / 760 driver.
/// @details Bridges the decoder/hw-interface stack with ROS 2 following the
/// nebula_sample pattern (online UDP mode / offline NebulaPackets replay),
/// extended with the topic set used by the Autoware pipeline:
///   - vanjee_points   : NebulaPoint layout (x,y,z,i,u8 return,u16 channel,
///                       azimuth, elevation, distance, u32 time_stamp ns)
///   - aw_points       : PointXYZIR (Autoware base)
///   - aw_points_ex    : PointXYZIRADT (absolute per-point time)
///   - pointcloud_raw  : vendor XYZIRT layout (drop-in for the vendor SDK)
class VanjeeRosWrapper : public rclcpp::Node
{
public:
  explicit VanjeeRosWrapper(const rclcpp::NodeOptions & options);
  ~VanjeeRosWrapper() override;

protected:
  void receive_cloud_packet_callback(
    std::vector<uint8_t> & packet,
    const drivers::connections::UdpSocket::RxMetadata & metadata);

private:
  struct OnlineMode
  {
    explicit OnlineMode(std::shared_ptr<const drivers::VanjeeSensorConfiguration> config)
    : hw_interface(std::make_shared<drivers::VanjeeHwInterface>(std::move(config)))
    {
    }

    std::shared_ptr<drivers::VanjeeHwInterface> hw_interface;
    rclcpp::Publisher<nebula_msgs::msg::NebulaPackets>::SharedPtr packets_pub;
    std::unique_ptr<nebula_msgs::msg::NebulaPackets> current_scan_packets_msg{
      std::make_unique<nebula_msgs::msg::NebulaPackets>()};
  };

  struct OfflineMode
  {
    rclcpp::Subscription<nebula_msgs::msg::NebulaPackets>::SharedPtr packets_sub;
  };

  struct Publishers
  {
    // agnocast 双路径（DDS 缺省逐位一致；见 vanjee_agnocast_transport.hpp 头注释）
    std::unique_ptr<PointCloudPublisher> vanjee_points;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr aw_points;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr aw_points_ex;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_raw;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr receive_duration_ms;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr decode_duration_ms;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr publish_duration_ms;
  };

  struct Diagnostics
  {
    explicit Diagnostics(rclcpp::Node * node) : updater(node) {}

    diagnostic_updater::Updater updater;
    std::optional<custom_diagnostic_tasks::RateBoundStatus> publish_rate;
    std::optional<LivenessMonitor> packet_liveness;
  };

  void initialize_diagnostics();
  void publish_pointcloud_callback(
    const drivers::NebulaPointCloudPtr & pointcloud, double timestamp_s);
  void receive_packets_message_callback(
    std::unique_ptr<nebula_msgs::msg::NebulaPackets> packets_msg);
  void process_packet(
    const std::vector<uint8_t> & packet, uint64_t receive_time_ns, uint64_t receive_duration_ns);
  void publish_debug_durations(
    uint64_t receive_duration_ns, uint64_t decode_duration_ns,
    uint64_t publish_duration_ns) const;

  std::shared_ptr<const drivers::VanjeeSensorConfiguration> config_;
  std::string frame_id_;
  Publishers publishers_;
  Diagnostics diagnostics_;
  std::optional<drivers::VanjeeDriver> driver_;

  std::variant<std::monostate, OfflineMode, OnlineMode> runtime_mode_;
  std::optional<rclcpp::OnShutdownCallbackHandle> shutdown_callback_handle_;
  /// 实例级时间尺度合理性门 5 s 日志节流时间戳（避免跨节点/跨测试共享 static 状态）
  int64_t last_time_scale_gate_log_ns_{0};
};

}  // namespace nebula::ros

#endif  // NEBULA_VANJEE__VANJEE_ROS_WRAPPER_HPP_
