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

#include "nebula_vanjee/vanjee_ros_wrapper.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nebula_core_ros/parameter_descriptors.hpp>
#include <nebula_core_ros/point_cloud_conversions.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstddef>
#include <cstdlib>
#include <limits>
#include <stdexcept>
#include <utility>

namespace nebula::ros
{

namespace
{
constexpr double k_ns_to_ms = 1e-6;

/// Expand `$(find-pkg-share <pkg>)` in a path. Launch files substitute this
/// syntax, but `ros2 run --params-file` does not — expanding here makes the
/// shipped config yaml work from every entry point (750 calibration paths).
std::string expand_pkg_share(const std::string & path)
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
    return path;  // unknown package: let the downstream file-open produce the error
  }
}

uint64_t current_system_time_ns()
{
  return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                 std::chrono::system_clock::now().time_since_epoch())
                                 .count());
}

template <typename T>
util::expected<T, ConfigError> declare_required_parameter(
  rclcpp::Node & node, const std::string & name,
  const rcl_interfaces::msg::ParameterDescriptor & descriptor)
{
  try {
    return node.declare_parameter<T>(name, descriptor);
  } catch (const std::exception & e) {
    return ConfigError{
      ConfigError::Code::PARAMETER_DECLARATION_FAILED,
      "Failed to declare/read parameter '" + name + "': " + e.what()};
  }
}

/// Vanjee return modes: the sensor sends 1st/2nd echo (echo_num 1/2).
/// "Dual" publishes both echoes; any single mode publishes the first echo.
drivers::ReturnMode parse_return_mode(const std::string & value)
{
  if (value == "Dual") return drivers::ReturnMode::DUAL;
  if (
    value == "First" || value == "SingleFirst" || value == "SingleLast" ||
    value == "SingleStrongest")
    return drivers::ReturnMode::FIRST;
  return drivers::ReturnMode::UNKNOWN;
}
}  // namespace

util::expected<drivers::VanjeeSensorConfiguration, ConfigError>
load_config_from_ros_parameters(
  rclcpp::Node & node, drivers::SensorModel model, std::string & frame_id,
  std::string & horizontal_angle_file, std::string & vertical_angle_file)
{
  drivers::VanjeeSensorConfiguration config{};
  config.sensor_model = model;

  const auto host_ip =
    declare_required_parameter<std::string>(node, "connection.host_ip", param_read_only());
  if (!host_ip.has_value()) return host_ip.error();
  config.host_ip = host_ip.value();

  const auto sensor_ip =
    declare_required_parameter<std::string>(node, "connection.sensor_ip", param_read_only());
  if (!sensor_ip.has_value()) return sensor_ip.error();
  config.sensor_ip = sensor_ip.value();

  const auto data_port =
    declare_required_parameter<int64_t>(node, "connection.data_port", param_read_only());
  if (!data_port.has_value()) return data_port.error();
  if (data_port.value() <= 0 || data_port.value() > 65535) {
    return ConfigError{
      ConfigError::Code::PARAMETER_VALIDATION_FAILED,
      "Parameter 'connection.data_port' must be in [1, 65535], got " +
        std::to_string(data_port.value())};
  }
  config.data_port = static_cast<uint16_t>(data_port.value());

  node.declare_parameter<std::string>(
    "connection.multicast_ip", config.multicast_ip, param_read_only());
  config.multicast_ip =
    node.get_parameter("connection.multicast_ip").as_string();

  config.sensor_difop_port = static_cast<uint16_t>(node.declare_parameter<int64_t>(
    "connection.sensor_difop_port", config.sensor_difop_port, param_read_only()));
  config.send_difop =
    node.declare_parameter<bool>("connection.send_difop", config.send_difop, param_read_only());
  config.udp_socket_receive_buffer_size_bytes = static_cast<uint32_t>(
    node.declare_parameter<int64_t>(
      "connection.udp_socket_receive_buffer_size_bytes",
      config.udp_socket_receive_buffer_size_bytes, param_read_only()));

  const auto polling_interval_ms = node.declare_parameter<int64_t>(
    "connection.polling_interval_ms", config.polling_interval_ms, param_read_only());
  if (polling_interval_ms <= 0 || polling_interval_ms > std::numeric_limits<int32_t>::max()) {
    return ConfigError{
      ConfigError::Code::PARAMETER_VALIDATION_FAILED,
      "Parameter 'connection.polling_interval_ms' must be in [1, INT32_MAX], got " +
        std::to_string(polling_interval_ms)};
  }
  config.polling_interval_ms = static_cast<int32_t>(polling_interval_ms);

  // Defaults follow the vendor const params per model.
  const float default_min_range = model == drivers::SensorModel::VANJEE_750 ? 0.01F : 0.5F;
  const float default_max_range = model == drivers::SensorModel::VANJEE_750 ? 30.0F : 260.0F;
  config.min_range = node.declare_parameter<double>(
    "decoder.min_range", default_min_range, param_read_write());
  config.max_range = node.declare_parameter<double>(
    "decoder.max_range", default_max_range, param_read_write());
  if (config.min_range >= config.max_range) {
    return ConfigError{
      ConfigError::Code::PARAMETER_VALIDATION_FAILED,
      "decoder.min_range must be smaller than decoder.max_range"};
  }

  const auto return_mode_str = declare_required_parameter<std::string>(
    node, "decoder.return_mode", param_read_write());
  if (!return_mode_str.has_value()) return return_mode_str.error();
  const auto return_mode = parse_return_mode(return_mode_str.value());
  if (return_mode == drivers::ReturnMode::UNKNOWN) {
    return ConfigError{
      ConfigError::Code::PARAMETER_VALIDATION_FAILED,
      "Parameter 'decoder.return_mode' must be Dual or a single mode "
      "(First/SingleFirst/SingleLast/SingleStrongest), got '" +
        return_mode_str.value() + "'"};
  }
  config.return_mode = return_mode;

  config.use_sensor_time =
    node.declare_parameter<bool>("decoder.use_sensor_time", true, param_read_write());
  // 票 07 B3:换算参数(PTP/TAI→UTC),默认 0.0,合入即行为不变。
  // 注意两版 wrapper 的 use_sensor_time declare 默认不对称:本版(完整版)默认
  // true(上一行),最小版 vanjee_ros_wrapper_minimal.cpp 的同名 declare 默认
  // false;yaml 是两版共同生效源,勿只改一处默认造成两版分叉。
  config.timestamp_offset_sec = node.declare_parameter<double>(
    "decoder.timestamp_offset_sec", 0.0, param_read_write());

  config.azimuth_min_deg =
    node.declare_parameter<double>("decoder.azimuth_min_deg", 0.0, param_read_write());
  config.azimuth_max_deg =
    node.declare_parameter<double>("decoder.azimuth_max_deg", 360.0, param_read_write());
  if (config.azimuth_min_deg < 0.0 || config.azimuth_max_deg > 360.0 ||
      config.azimuth_min_deg >= config.azimuth_max_deg) {
    return ConfigError{
      ConfigError::Code::PARAMETER_VALIDATION_FAILED,
      "decoder.azimuth_min_deg/azimuth_max_deg must satisfy 0 <= min < max <= 360"};
  }

  frame_id = node.declare_parameter<std::string>("frame_id", "vanjee_lidar", param_read_write());
  config.frame_id = frame_id;

  if (model == drivers::SensorModel::VANJEE_750) {
    horizontal_angle_file = node.declare_parameter<std::string>(
      "calibration.horizontal_angle_file", "", param_read_only());
    vertical_angle_file = node.declare_parameter<std::string>(
      "calibration.vertical_angle_file", "", param_read_only());
    horizontal_angle_file = expand_pkg_share(horizontal_angle_file);
    vertical_angle_file = expand_pkg_share(vertical_angle_file);
    if (horizontal_angle_file.empty() || vertical_angle_file.empty()) {
      return ConfigError{
        ConfigError::Code::PARAMETER_VALIDATION_FAILED,
        "Vanjee750 requires calibration.horizontal_angle_file (HA csv) and "
        "calibration.vertical_angle_file (VA csv)"};
    }
  }

  return config;
}

VanjeeRosWrapper::VanjeeRosWrapper(const rclcpp::NodeOptions & options)
: Node("vanjee_ros_wrapper", rclcpp::NodeOptions(options).use_intra_process_comms(true)),
  diagnostics_(this),
  runtime_mode_(std::monostate{})
{
  const bool launch_hw = declare_parameter<bool>("launch_hw", true, param_read_only());
  // Optional topic set: Autoware only consumes vanjee_points (remapped to
  // pointcloud_raw_ex). The AW legacy layouts are kept behind parameters so
  // the vehicle config can leave them out of the graph entirely.
  const bool publish_aw_points =
    declare_parameter<bool>("publish.aw_points", true, param_read_only());
  const bool publish_aw_points_ex =
    declare_parameter<bool>("publish.aw_points_ex", true, param_read_only());
  const bool publish_pointcloud_raw =
    declare_parameter<bool>("publish.pointcloud_raw", true, param_read_only());
  const bool publish_packets = declare_parameter<bool>("publish.packets", true, param_read_only());
  const bool publish_debug = declare_parameter<bool>("publish.debug", true, param_read_only());
  const auto model_str = declare_parameter<std::string>("sensor_model", "Vanjee760");
  const auto model = drivers::sensor_model_from_string(model_str);
  if (model != drivers::SensorModel::VANJEE_750 && model != drivers::SensorModel::VANJEE_760) {
    throw std::runtime_error("sensor_model must be Vanjee750 or Vanjee760, got '" + model_str + "'");
  }

  std::string horizontal_angle_file, vertical_angle_file;
  const auto config_or_error =
    load_config_from_ros_parameters(*this, model, frame_id_, horizontal_angle_file, vertical_angle_file);
  if (!config_or_error.has_value()) {
    throw std::runtime_error("Invalid Vanjee configuration: " + config_or_error.error().message);
  }
  auto loaded_config = config_or_error.value();
  loaded_config.enable_debug_timing = publish_debug;
  config_ = std::make_shared<drivers::VanjeeSensorConfiguration>(std::move(loaded_config));

  std::shared_ptr<drivers::VanjeeCalibrationConfiguration> calibration;
  if (model == drivers::SensorModel::VANJEE_750) {
    const auto calibration_or_error = drivers::VanjeeCalibrationConfiguration::from_files(
      horizontal_angle_file, vertical_angle_file);
    if (!calibration_or_error.has_value()) {
      throw std::runtime_error(
        "Failed to load 750 calibration: " + calibration_or_error.error());
    }
    calibration = std::make_shared<drivers::VanjeeCalibrationConfiguration>(
      calibration_or_error.value());
    RCLCPP_INFO(
      get_logger(), "Loaded 750 calibration %zux%zu (HA/VA, incl. 20-entry margin)",
      calibration->rows(), calibration->cols());
  }

  publishers_.vanjee_points =
    make_vanjee_points_publisher(this, "vanjee_points", rclcpp::SensorDataQoS());
  if (publish_aw_points) {
    publishers_.aw_points =
      create_publisher<sensor_msgs::msg::PointCloud2>("aw_points", rclcpp::SensorDataQoS());
  }
  if (publish_aw_points_ex) {
    publishers_.aw_points_ex =
      create_publisher<sensor_msgs::msg::PointCloud2>("aw_points_ex", rclcpp::SensorDataQoS());
  }
  if (publish_pointcloud_raw) {
    publishers_.pointcloud_raw =
      create_publisher<sensor_msgs::msg::PointCloud2>("pointcloud_raw", rclcpp::SensorDataQoS());
  }
  if (publish_debug) {
    publishers_.receive_duration_ms =
      create_publisher<std_msgs::msg::Float64>("debug/receive_duration_ms", 10);
    publishers_.decode_duration_ms =
      create_publisher<std_msgs::msg::Float64>("debug/decode_duration_ms", 10);
    publishers_.publish_duration_ms =
      create_publisher<std_msgs::msg::Float64>("debug/publish_duration_ms", 10);
  }

  initialize_diagnostics();

  driver_.emplace(
    config_, calibration,
    [this](const drivers::NebulaPointCloudPtr & pointcloud, double timestamp_s) {
      publish_pointcloud_callback(pointcloud, timestamp_s);
    });

  if (launch_hw) {
    runtime_mode_.emplace<OnlineMode>(config_);
    auto & online_mode = std::get<OnlineMode>(runtime_mode_);
    if (publish_packets) {
      online_mode.packets_pub = create_publisher<nebula_msgs::msg::NebulaPackets>(
        "vanjee_packets", rclcpp::SensorDataQoS());
    }

    const auto callback_result = online_mode.hw_interface->register_scan_callback(
      [this](
        std::vector<uint8_t> & raw_packet,
        const drivers::connections::UdpSocket::RxMetadata & metadata) {
        receive_cloud_packet_callback(raw_packet, metadata);
      });
    if (!callback_result.has_value()) {
      throw std::runtime_error(
        "Failed to register Vanjee packet callback: " + callback_result.error().message);
    }

    const auto stream_start_result = online_mode.hw_interface->sensor_interface_start();
    if (!stream_start_result.has_value()) {
      throw std::runtime_error(
        "Failed to start Vanjee stream: " +
        std::string(drivers::VanjeeHwInterface::to_cstr(stream_start_result.error().code)) +
        ": " + stream_start_result.error().message);
    }
    // 注册上下文停机回调：同容器多实例收到 shutdown 时并行置位停止标志，避免析构串行叠加 poll 超时
    shutdown_callback_handle_ =
      get_node_base_interface()->get_context()->add_on_shutdown_callback(
        [weak_hw = std::weak_ptr<drivers::VanjeeHwInterface>(online_mode.hw_interface)]() {
          if (auto hw = weak_hw.lock()) {
            hw->request_stop();
          }
        });
    RCLCPP_INFO(
      get_logger(), "Vanjee online: %s @ %s:%d (sensor %s)", model_str.c_str(),
      config_->host_ip.c_str(), config_->data_port, config_->sensor_ip.c_str());
  } else {
    runtime_mode_.emplace<OfflineMode>();
    auto & offline_mode = std::get<OfflineMode>(runtime_mode_);
    offline_mode.packets_sub = create_subscription<nebula_msgs::msg::NebulaPackets>(
      "vanjee_packets", rclcpp::SensorDataQoS(),
      [this](std::unique_ptr<nebula_msgs::msg::NebulaPackets> packets_msg) {
        receive_packets_message_callback(std::move(packets_msg));
      });
    RCLCPP_INFO(
      get_logger(), "Hardware connection disabled, listening for packets on %s",
      offline_mode.packets_sub->get_topic_name());
  }
}

VanjeeRosWrapper::~VanjeeRosWrapper()
{
  if (shutdown_callback_handle_) {
    get_node_base_interface()->get_context()->remove_on_shutdown_callback(
      *shutdown_callback_handle_);
    shutdown_callback_handle_.reset();
  }
  auto * online_mode = std::get_if<OnlineMode>(&runtime_mode_);
  if (!online_mode) {
    return;
  }
  online_mode->hw_interface->sensor_interface_stop();
}

void VanjeeRosWrapper::initialize_diagnostics()
{
  const double min_ok_hz =
    declare_parameter<double>("diagnostics.pointcloud_publish_rate.frequency_ok.min_hz", 8.0);
  const double max_ok_hz =
    declare_parameter<double>("diagnostics.pointcloud_publish_rate.frequency_ok.max_hz", 12.0);
  const double min_warn_hz =
    declare_parameter<double>("diagnostics.pointcloud_publish_rate.frequency_warn.min_hz", 7.0);
  const double max_warn_hz =
    declare_parameter<double>("diagnostics.pointcloud_publish_rate.frequency_warn.max_hz", 13.0);
  const auto num_frame_transition = static_cast<size_t>(declare_parameter<int64_t>(
    "diagnostics.pointcloud_publish_rate.num_frame_transition", 1));
  const auto packet_liveness_timeout_ms =
    declare_parameter<int64_t>("diagnostics.packet_liveness.timeout_ms", 1000);

  diagnostics_.publish_rate.emplace(
    this, custom_diagnostic_tasks::RateBoundStatusParam{min_ok_hz, max_ok_hz},
    custom_diagnostic_tasks::RateBoundStatusParam{min_warn_hz, max_warn_hz},
    std::max<size_t>(1, num_frame_transition), false, true, "pointcloud publish rate");
  diagnostics_.packet_liveness.emplace(
    "packet_receive", this,
    rclcpp::Duration::from_seconds(
      std::chrono::duration<double, std::milli>(packet_liveness_timeout_ms).count() * 1e-3));

  diagnostics_.updater.setHardwareID(frame_id_);
  diagnostics_.updater.add(diagnostics_.publish_rate.value());
  diagnostics_.updater.add(diagnostics_.packet_liveness.value());
  diagnostics_.updater.force_update();
}

void VanjeeRosWrapper::publish_pointcloud_callback(
  const drivers::NebulaPointCloudPtr & pointcloud, double timestamp_s)
{
  if (!pointcloud) {
    return;
  }

  const rclcpp::Time cloud_stamp(static_cast<int64_t>(timestamp_s * 1e9));
  const auto publish_all = [this, &cloud_stamp](sensor_msgs::msg::PointCloud2 msg,
                                                const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pub) {
    msg.header.stamp = cloud_stamp;
    msg.header.frame_id = frame_id_;
    pub->publish(std::move(msg));
  };

  if (publishers_.vanjee_points->get_subscription_count() > 0) {
    // agnocast 双路径发布器：publish_from 内部按编译门/运行门选 shm loaned
    // 就地填充或堆构造直发（vanjee_agnocast_transport.hpp）
    auto msg = nebula::ros::to_ros_msg(*pointcloud);
    msg.header.stamp = cloud_stamp;
    msg.header.frame_id = frame_id_;
    publishers_.vanjee_points->publish_from(msg);
  }
  if (publishers_.aw_points && publishers_.aw_points->get_subscription_count() > 0) {
    publish_all(
      nebula::ros::to_ros_msg(drivers::convert_point_xyzircaedt_to_point_xyzir(*pointcloud)),
      publishers_.aw_points);
  }
  if (publishers_.aw_points_ex && publishers_.aw_points_ex->get_subscription_count() > 0) {
    publish_all(
      nebula::ros::to_ros_msg(
        drivers::convert_point_xyzircaedt_to_point_xyziradt(*pointcloud, timestamp_s)),
      publishers_.aw_points_ex);
  }
  if (publishers_.pointcloud_raw && publishers_.pointcloud_raw->get_subscription_count() > 0) {
    // Vendor-compatible XYZIRT layout (see PointXYZIRT docs).
    drivers::PointCloud<PointXYZIRT> raw_cloud;
    raw_cloud.reserve(pointcloud->size());
    for (const auto & point : *pointcloud) {
      raw_cloud.push_back(PointXYZIRT{
        point.x, point.y, point.z, static_cast<float>(point.intensity), point.channel, 0,
        static_cast<double>(point.time_stamp) * 1e-9});
    }
    publish_all(nebula::ros::to_ros_msg(raw_cloud), publishers_.pointcloud_raw);
  }

  diagnostics_.publish_rate->tick();
}

void VanjeeRosWrapper::receive_cloud_packet_callback(
  std::vector<uint8_t> & packet, const drivers::connections::UdpSocket::RxMetadata & metadata)
{
  diagnostics_.packet_liveness->tick();

  // 仅在内核 SO_TIMESTAMP 缺失时按需读取系统时钟，且同一包内复用该时间戳
  const uint64_t receive_time_ns =
    metadata.timestamp_ns.has_value() ? *metadata.timestamp_ns : current_system_time_ns();

  auto * online_mode = std::get_if<OnlineMode>(&runtime_mode_);
  if (
    online_mode && online_mode->packets_pub &&
    online_mode->packets_pub->get_subscription_count() > 0) {
    if (!online_mode->current_scan_packets_msg) {
      online_mode->current_scan_packets_msg = std::make_unique<nebula_msgs::msg::NebulaPackets>();
    }

    nebula_msgs::msg::NebulaPacket packet_msg{};
    packet_msg.stamp.sec = static_cast<int32_t>(receive_time_ns / 1'000'000'000ULL);
    packet_msg.stamp.nanosec = static_cast<uint32_t>(receive_time_ns % 1'000'000'000ULL);
    packet_msg.data = packet;
    if (online_mode->current_scan_packets_msg->packets.empty()) {
      online_mode->current_scan_packets_msg->header.stamp = packet_msg.stamp;
      online_mode->current_scan_packets_msg->header.frame_id = frame_id_;
    }
    online_mode->current_scan_packets_msg->packets.emplace_back(std::move(packet_msg));
  }

  process_packet(packet, receive_time_ns, metadata.packet_perf_counters.receive_duration_ns);
}

void VanjeeRosWrapper::receive_packets_message_callback(
  std::unique_ptr<nebula_msgs::msg::NebulaPackets> packets_msg)
{
  if (!packets_msg) {
    return;
  }

  if (!std::holds_alternative<OfflineMode>(runtime_mode_)) {
    RCLCPP_ERROR_ONCE(
      get_logger(),
      "Ignoring NebulaPackets. Launch with launch_hw:=false to enable NebulaPackets replay.");
    return;
  }

  for (const auto & packet_msg : packets_msg->packets) {
    diagnostics_.packet_liveness->tick();
    const uint64_t receive_time_ns =
      static_cast<uint64_t>(packet_msg.stamp.sec) * 1'000'000'000ULL + packet_msg.stamp.nanosec;
    process_packet(packet_msg.data, receive_time_ns, 0U);
  }
}

void VanjeeRosWrapper::process_packet(
  const std::vector<uint8_t> & packet, const uint64_t receive_time_ns,
  const uint64_t receive_duration_ns)
{
  if (!driver_) {
    return;
  }

  const auto decode_result = driver_->parse_cloud_packet(packet, receive_time_ns);
  if (config_->enable_debug_timing) {
    publish_debug_durations(
      receive_duration_ns, decode_result.decode_time_ns, decode_result.callback_time_ns);
  }

  if (!decode_result.metadata_or_error.has_value()) {
    const auto error = decode_result.metadata_or_error.error();
    if (error != drivers::VanjeeDecodeError::NOT_MSOP) {
      // NOT_MSOP is expected (DIFOP frames share the port); everything else
      // means live data points are being dropped — surface it above DEBUG.
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Vanjee packet decode failed (error %u)%s",
        static_cast<unsigned>(error),
        error == drivers::VanjeeDecodeError::PACKET_PARSE_FAILED
          ? ": checksum/tail rejected the packet (BCC/CRC rule vs firmware, "
            "see docs/vanjee/TROUBLESHOOTING.md)"
          : "");
    }
    return;
  }

  // 票 07 B4:失锁可见,与打戳开关解耦——clock_source != 3 即 5s 节流告警,
  // use_sensor_time=true 时升级 ERROR(失锁直接影响戳语义),false 时保持
  // WARN(失锁暂不影响收包戳,但影响未来切换与诊断)。不回退收包戳:时戳
  // 继续取包内,自由钟漂移由本告警与判据暴露(fail-visible)。
  const auto metadata = decode_result.metadata_or_error.value();
  if (metadata.clock_source != drivers::VANJEE_CLOCK_SOURCE_PTP) {
    if (config_->use_sensor_time) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Vanjee clock lost (frame_id=%s): clock_source=%u, expected 3 (PTP); "
        "use_sensor_time=true stamps follow the free-running sensor clock",
        frame_id_.c_str(), metadata.clock_source);
    } else {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Vanjee clock lost (frame_id=%s): clock_source=%u, expected 3 (PTP); "
        "stamps still use host receive time (use_sensor_time=false), lock state "
        "affects the future stamp-source switch",
        frame_id_.c_str(), metadata.clock_source);
    }
  }

  // 票 07 票外加固(用户已同意):时间尺度合理性门,只在 use_sensor_time=true
  // 路径生效。复用包接收时刻(SO_TIMESTAMP 内核戳或按需读取的 system_clock)
  // 避免逐包调用 system_clock;仅离线包 stamp=0 退化场景于闭合帧回退读钟一次。
  if (config_->use_sensor_time) {
    const uint64_t host_ref_ns =
      receive_time_ns != 0 ? receive_time_ns
                           : (metadata.did_scan_complete ? current_system_time_ns() : 0ULL);
    if (host_ref_ns != 0) {
      const int64_t delta_ns =
        static_cast<int64_t>(metadata.selected_scan_timestamp_ns) -
        static_cast<int64_t>(host_ref_ns);
      if (std::llabs(delta_ns) > drivers::VANJEE_STAMP_SCALE_GATE_NS) {
        const int64_t now_ns = get_clock()->now().nanoseconds();
        if (
          last_time_scale_gate_log_ns_ == 0 ||
          (now_ns - last_time_scale_gate_log_ns_) >= 5'000'000'000LL) {
          last_time_scale_gate_log_ns_ = now_ns;
          RCLCPP_ERROR(
            get_logger(),
            "Vanjee time scale gate (frame_id=%s): converted sensor stamp deviates "
            "%.3f s from host clock (|delta| > 5 s), timestamp_offset_sec=%.3f. "
            "Common causes: sensor-side UTC offset vs driver offset mismatch "
            "(760A: utc_offset=0 -> driver -37, utc_offset=37 -> driver 0; "
            "750E: always -37), or sensor not locked/synchronized. Report-only: "
            "stamp kept, no frame dropped.",
            frame_id_.c_str(), static_cast<double>(delta_ns) * 1e-9,
            config_->timestamp_offset_sec);
        }
      }
    }
  }

  auto * online_mode = std::get_if<OnlineMode>(&runtime_mode_);
  if (
    online_mode && online_mode->packets_pub &&
    decode_result.metadata_or_error.value().did_scan_complete &&
    online_mode->current_scan_packets_msg &&
    !online_mode->current_scan_packets_msg->packets.empty()) {
    online_mode->packets_pub->publish(std::move(online_mode->current_scan_packets_msg));
    online_mode->current_scan_packets_msg = std::make_unique<nebula_msgs::msg::NebulaPackets>();
  }
}

void VanjeeRosWrapper::publish_debug_durations(
  uint64_t receive_duration_ns, uint64_t decode_duration_ns, uint64_t publish_duration_ns) const
{
  const auto publish_metric = [](const auto & publisher, const uint64_t duration_ns) {
    if (!publisher) {
      return;
    }
    if (
      publisher->get_subscription_count() == 0 &&
      publisher->get_intra_process_subscription_count() == 0) {
      return;
    }

    std_msgs::msg::Float64 msg;
    msg.data = static_cast<double>(duration_ns) * k_ns_to_ms;
    publisher->publish(msg);
  };

  publish_metric(publishers_.receive_duration_ms, receive_duration_ns);
  publish_metric(publishers_.decode_duration_ms, decode_duration_ns);
  publish_metric(publishers_.publish_duration_ms, publish_duration_ns);
}

}  // namespace nebula::ros

RCLCPP_COMPONENTS_REGISTER_NODE(nebula::ros::VanjeeRosWrapper)
