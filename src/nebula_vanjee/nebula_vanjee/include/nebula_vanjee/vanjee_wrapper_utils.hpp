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

#ifndef NEBULA_VANJEE__VANJEE_WRAPPER_UTILS_HPP_
#define NEBULA_VANJEE__VANJEE_WRAPPER_UTILS_HPP_

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nebula_core_common/point_cloud.hpp>
#include <nebula_core_common/util/expected.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <vanjee_common/vanjee_common.hpp>
#include <vanjee_decoders/vanjee_driver.hpp>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

namespace nebula::ros
{

namespace wrapper_detail
{
inline uint8_t to_ros_point_field_datatype(drivers::PointField::DataType datatype)
{
  switch (datatype) {
    case drivers::PointField::DataType::Int8:
      return sensor_msgs::msg::PointField::INT8;
    case drivers::PointField::DataType::UInt8:
      return sensor_msgs::msg::PointField::UINT8;
    case drivers::PointField::DataType::Int16:
      return sensor_msgs::msg::PointField::INT16;
    case drivers::PointField::DataType::UInt16:
      return sensor_msgs::msg::PointField::UINT16;
    case drivers::PointField::DataType::Int32:
      return sensor_msgs::msg::PointField::INT32;
    case drivers::PointField::DataType::UInt32:
      return sensor_msgs::msg::PointField::UINT32;
    case drivers::PointField::DataType::Float32:
      return sensor_msgs::msg::PointField::FLOAT32;
    case drivers::PointField::DataType::Float64:
      return sensor_msgs::msg::PointField::FLOAT64;
    default:
      throw std::runtime_error("Invalid PointField::DataType");
  }
}
}  // namespace wrapper_detail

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
    ros_field.datatype = wrapper_detail::to_ros_point_field_datatype(field.datatype);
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

/// @brief 厂家兼容 XYZIRT 点云布局（对应 Vanjee SDK POINT_TYPE=XYZIRT，供完整版与最小版共用）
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

/// @brief 展开路径中的 `$(find-pkg-share <pkg>)` 占位符，兼容 ros2 run --params-file 入口
inline std::string expand_pkg_share(const std::string & path)
{
  const std::string marker = "$(find-pkg-share ";
  const auto start = path.find(marker);
  if (start == std::string::npos) {
    return path;
  }
  const auto end = path.find(')', start);
  if (end == std::string::npos) {
    return path;
  }
  const auto package = path.substr(start + marker.size(), end - start - marker.size());
  try {
    return path.substr(0, start) +
           ament_index_cpp::get_package_share_directory(package) + path.substr(end + 1);
  } catch (const std::exception &) {
    return path;
  }
}

/// @brief 读取当前主机系统时钟纳秒戳（用于缺少 SO_TIMESTAMP 时的按需回退）
inline uint64_t current_system_time_ns()
{
  return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                 std::chrono::system_clock::now().time_since_epoch())
                                 .count());
}

/// @brief 解析回波模式配置字符串（Dual 或单回波）
inline drivers::ReturnMode parse_return_mode(const std::string & value)
{
  if (value == "Dual") return drivers::ReturnMode::DUAL;
  if (
    value == "First" || value == "SingleFirst" || value == "SingleLast" ||
    value == "SingleStrongest")
    return drivers::ReturnMode::FIRST;
  return drivers::ReturnMode::UNKNOWN;
}

/// @brief 校验 connection.polling_interval_ms 是否处于正整数区间 [1, INT32_MAX]
inline util::expected<int32_t, std::string> validate_polling_interval_ms(
  int64_t polling_interval_ms)
{
  if (polling_interval_ms <= 0 || polling_interval_ms > std::numeric_limits<int32_t>::max()) {
    return std::string(
      "Parameter 'connection.polling_interval_ms' must be in [1, INT32_MAX], got " +
      std::to_string(polling_interval_ms));
  }
  return static_cast<int32_t>(polling_interval_ms);
}

/// @brief 统一订阅门控判据：同时检测跨进程 DDS 与同容器进程内订阅数
template <typename PublisherPtr>
inline bool has_ros_subscribers(const PublisherPtr & publisher)
{
  return publisher &&
         (publisher->get_subscription_count() > 0 ||
          publisher->get_intra_process_subscription_count() > 0);
}

/// @brief 时间尺度合理性门：use_sensor_time=true 且偏差超过 VANJEE_STAMP_SCALE_GATE_NS 时 5s 节流报错（仅报告不丢帧）
inline void check_vanjee_stamp_scale_gate(
  bool use_sensor_time, uint64_t receive_time_ns, uint64_t selected_scan_timestamp_ns,
  bool did_scan_complete, double timestamp_offset_sec, const std::string & frame_id,
  const rclcpp::Logger & logger, rclcpp::Clock & clock, int64_t & last_log_ns)
{
  if (!use_sensor_time) {
    return;
  }
  const uint64_t host_ref_ns =
    receive_time_ns != 0 ? receive_time_ns
                         : (did_scan_complete ? current_system_time_ns() : 0ULL);
  if (host_ref_ns == 0) {
    return;
  }
  const int64_t delta_ns =
    static_cast<int64_t>(selected_scan_timestamp_ns) - static_cast<int64_t>(host_ref_ns);
  if (std::llabs(delta_ns) > drivers::VANJEE_STAMP_SCALE_GATE_NS) {
    constexpr int64_t k_gate_throttle_ns = 5'000'000'000LL;
    const int64_t now_ns = clock.now().nanoseconds();
    if (last_log_ns == 0 || (now_ns - last_log_ns) >= k_gate_throttle_ns) {
      last_log_ns = now_ns;
      RCLCPP_ERROR(
        logger,
        "Vanjee time scale gate (frame_id=%s): converted sensor stamp deviates "
        "%.3f s from host clock (|delta| > 5 s), timestamp_offset_sec=%.3f. "
        "Common causes: sensor-side UTC offset vs driver offset mismatch "
        "(760A: utc_offset=0 -> driver -37, utc_offset=37 -> driver 0; "
        "750E: always -37), or sensor not locked/synchronized. Report-only: "
        "stamp kept, no frame dropped.",
        frame_id.c_str(), static_cast<double>(delta_ns) * 1e-9, timestamp_offset_sec);
    }
  }
}

}  // namespace nebula::ros

#endif  // NEBULA_VANJEE__VANJEE_WRAPPER_UTILS_HPP_
