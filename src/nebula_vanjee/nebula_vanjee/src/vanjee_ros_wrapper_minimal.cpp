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
//
// 最小依赖版 Vanjee 驱动节点（上车保底用）。
//
// 与完整版 vanjee_ros_wrapper 的区别：
//   - 不依赖 nebula_core_ros（即不依赖 diagnostic_updater / rosbag2_storage /
//     libpng++），只依赖 rclcpp 核心 + sensor_msgs/std_msgs/nebula_msgs，
//     任何源码编译的 Humble 环境都能编译；
//   - 无 diagnostics 诊断上报，改为本地日志形式的丢包/停流告警；
//   - 普通 main() 可执行（非 component）。
// 参数名与完整版一致，可直接使用同一份 config/*.param.yaml。
// 解码内核（vanjee_decoders / vanjee_hw_interfaces）与完整版完全相同，
// 输出点云逐位一致（已由单元测试覆盖）。

#include <vanjee_common/vanjee_common.hpp>

#include <nebula_core_common/point_cloud.hpp>
#include <nebula_core_common/point_types.hpp>

#include <vanjee_decoders/vanjee_driver.hpp>
#include <vanjee_hw_interfaces/vanjee_hw_interface.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nebula_msgs/msg/nebula_packet.hpp>
#include <nebula_msgs/msg/nebula_packets.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include <array>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace nebula::ros
{

namespace
{
/// Expand `$(find-pkg-share <pkg>)` so the shipped config yaml works from
/// every entry point (ros2 run does not evaluate launch substitutions).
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
    return path;
  }
}

uint64_t current_system_time_ns()
{
  return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                 std::chrono::system_clock::now().time_since_epoch())
                                 .count());
}

/// 厂家兼容 XYZIRT 布局（与完整版/厂家 SDK 一致）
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

sensor_msgs::msg::PointField to_ros_field(const drivers::PointField & field)
{
  sensor_msgs::msg::PointField ros_field;
  using DT = drivers::PointField::DataType;
  ros_field.name = field.name;
  ros_field.offset = field.offset;
  ros_field.count = field.count;
  switch (field.datatype) {
    case DT::Int8:    ros_field.datatype = sensor_msgs::msg::PointField::INT8;    break;
    case DT::UInt8:   ros_field.datatype = sensor_msgs::msg::PointField::UINT8;   break;
    case DT::Int16:   ros_field.datatype = sensor_msgs::msg::PointField::INT16;   break;
    case DT::UInt16:  ros_field.datatype = sensor_msgs::msg::PointField::UINT16;  break;
    case DT::Int32:   ros_field.datatype = sensor_msgs::msg::PointField::INT32;   break;
    case DT::UInt32:  ros_field.datatype = sensor_msgs::msg::PointField::UINT32;  break;
    case DT::Float32: ros_field.datatype = sensor_msgs::msg::PointField::FLOAT32; break;
    case DT::Float64: ros_field.datatype = sensor_msgs::msg::PointField::FLOAT64; break;
  }
  return ros_field;
}

template <typename PointT>
sensor_msgs::msg::PointCloud2 to_ros_msg(const drivers::PointCloud<PointT> & cloud)
{
  sensor_msgs::msg::PointCloud2 msg;
  msg.height = 1;
  msg.width = static_cast<uint32_t>(cloud.size());
  for (const auto & field : PointT::fields()) {
    msg.fields.push_back(to_ros_field(field));
  }
  msg.point_step = static_cast<uint32_t>(sizeof(PointT));
  msg.row_step = msg.point_step * msg.width;
  msg.is_bigendian = false;
  msg.is_dense = true;
  const size_t data_size = cloud.size() * sizeof(PointT);
  msg.data.resize(data_size);
  if (!cloud.empty()) {
    std::memcpy(msg.data.data(), cloud.data(), data_size);
  }
  return msg;
}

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

class VanjeeMinimalNode : public rclcpp::Node
{
public:
  explicit VanjeeMinimalNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("vanjee_ros_wrapper_minimal", options)
  {
    load_config();

    // Optional topic set (same parameter names as the full wrapper; the
    // vehicle config disables the AW legacy layouts Autoware never reads).
    const bool publish_aw_points = declare_parameter<bool>("publish.aw_points", true);
    const bool publish_pointcloud_raw = declare_parameter<bool>("publish.pointcloud_raw", true);
    const bool publish_packets = declare_parameter<bool>("publish.packets", true);

    vanjee_points_pub_ =
      create_publisher<sensor_msgs::msg::PointCloud2>("vanjee_points", rclcpp::SensorDataQoS());
    if (publish_aw_points) {
      aw_points_pub_ =
        create_publisher<sensor_msgs::msg::PointCloud2>("aw_points", rclcpp::SensorDataQoS());
    }
    if (publish_pointcloud_raw) {
      raw_pub_ =
        create_publisher<sensor_msgs::msg::PointCloud2>("pointcloud_raw", rclcpp::SensorDataQoS());
    }

    driver_.emplace(
      config_, calibration_,
      [this](const drivers::NebulaPointCloudPtr & pointcloud, double timestamp_s) {
        publish_pointcloud(pointcloud, timestamp_s);
      });

    if (launch_hw_) {
      online_.emplace(config_);
      if (publish_packets) {
        online_->packets_pub = create_publisher<nebula_msgs::msg::NebulaPackets>(
          "vanjee_packets", rclcpp::SensorDataQoS());
      }
      online_->hw_interface->register_scan_callback(
        [this](std::vector<uint8_t> & packet,
               const drivers::connections::UdpSocket::RxMetadata & metadata) {
          on_packet(packet, metadata);
        });
      const auto started = online_->hw_interface->sensor_interface_start();
      if (!started.has_value()) {
        RCLCPP_ERROR(
          get_logger(), "UDP 启动失败: %s (%s)",
          drivers::VanjeeHwInterface::to_cstr(started.error().code),
          started.error().message.c_str());
        throw std::runtime_error("sensor_interface_start failed");
      }
      shutdown_callback_handle_ =
        get_node_base_interface()->get_context()->add_on_shutdown_callback(
          [weak_hw = std::weak_ptr<drivers::VanjeeHwInterface>(online_->hw_interface)]() {
            if (auto hw = weak_hw.lock()) {
              hw->request_stop();
            }
          });
      RCLCPP_INFO(
        get_logger(), "在线模式: 监听 %s:%u (传感器 %s)", config_->host_ip.c_str(),
        config_->data_port, config_->sensor_ip.c_str());
    } else {
      offline_sub_ = create_subscription<nebula_msgs::msg::NebulaPackets>(
        "vanjee_packets", rclcpp::SensorDataQoS(),
        [this](std::unique_ptr<nebula_msgs::msg::NebulaPackets> msg) {
          for (const auto & packet : msg->packets) {
            const uint64_t rx_ns =
              static_cast<uint64_t>(packet.stamp.sec) * 1'000'000'000ULL + packet.stamp.nanosec;
            decode(packet.data, rx_ns, false);
          }
        });
      RCLCPP_INFO(get_logger(), "离线回放模式: 等待 /vanjee_packets");
    }

    liveness_timer_ = create_wall_timer(
      std::chrono::seconds(1), [this] { check_liveness(); });
  }

  ~VanjeeMinimalNode() override
  {
    if (shutdown_callback_handle_) {
      get_node_base_interface()->get_context()->remove_on_shutdown_callback(
        *shutdown_callback_handle_);
      shutdown_callback_handle_.reset();
    }
    if (online_) {
      online_->hw_interface->sensor_interface_stop();
    }
  }

private:
  struct OnlineMode
  {
    explicit OnlineMode(std::shared_ptr<const drivers::VanjeeSensorConfiguration> config)
    : hw_interface(std::make_shared<drivers::VanjeeHwInterface>(std::move(config)))
    {
    }
    std::shared_ptr<drivers::VanjeeHwInterface> hw_interface;
    rclcpp::Publisher<nebula_msgs::msg::NebulaPackets>::SharedPtr packets_pub;
    std::unique_ptr<nebula_msgs::msg::NebulaPackets> current_scan{
      std::make_unique<nebula_msgs::msg::NebulaPackets>()};
  };

  void load_config()
  {
    config_ = std::make_shared<drivers::VanjeeSensorConfiguration>();
    auto & cfg = *config_;

    launch_hw_ = declare_parameter<bool>("launch_hw", true);
    const auto model_str = declare_parameter<std::string>("sensor_model", "Vanjee760");
    cfg.sensor_model = drivers::sensor_model_from_string(model_str);
    if (cfg.sensor_model != drivers::SensorModel::VANJEE_750 &&
        cfg.sensor_model != drivers::SensorModel::VANJEE_760) {
      throw std::runtime_error("sensor_model 必须是 Vanjee750 或 Vanjee760, 实际: " + model_str);
    }

    frame_id_ = declare_parameter<std::string>("frame_id", "vanjee_lidar");
    cfg.frame_id = frame_id_;
    cfg.host_ip = declare_parameter<std::string>("connection.host_ip", "0.0.0.0");
    cfg.sensor_ip = declare_parameter<std::string>("connection.sensor_ip", "0.0.0.0");
    cfg.data_port =
      static_cast<uint16_t>(declare_parameter<int64_t>("connection.data_port", 2001));
    cfg.multicast_ip = declare_parameter<std::string>("connection.multicast_ip", "0.0.0.0");
    cfg.sensor_difop_port =
      static_cast<uint16_t>(declare_parameter<int64_t>("connection.sensor_difop_port", 3333));
    cfg.send_difop = declare_parameter<bool>("connection.send_difop", false);
    cfg.udp_socket_receive_buffer_size_bytes = static_cast<uint32_t>(
      declare_parameter<int64_t>(
        "connection.udp_socket_receive_buffer_size_bytes",
        cfg.udp_socket_receive_buffer_size_bytes));
    const auto polling_interval_ms = declare_parameter<int64_t>(
      "connection.polling_interval_ms", cfg.polling_interval_ms);
    if (polling_interval_ms <= 0 || polling_interval_ms > std::numeric_limits<int32_t>::max()) {
      throw std::runtime_error(
        "connection.polling_interval_ms 必须在 [1, INT32_MAX] 范围内，实际: " +
        std::to_string(polling_interval_ms));
    }
    cfg.polling_interval_ms = static_cast<int32_t>(polling_interval_ms);

    const float default_min = cfg.sensor_model == drivers::SensorModel::VANJEE_750 ? 0.01F : 0.5F;
    const float default_max = cfg.sensor_model == drivers::SensorModel::VANJEE_750 ? 30.0F : 260.0F;
    cfg.min_range = declare_parameter<double>("decoder.min_range", default_min);
    cfg.max_range = declare_parameter<double>("decoder.max_range", default_max);
    cfg.use_sensor_time = declare_parameter<bool>("decoder.use_sensor_time", false);
    // 票 07 B3:换算参数(PTP/TAI→UTC),默认 0.0,合入即行为不变。
    // 注意两版 wrapper 的 use_sensor_time declare 默认不对称:最小版(本行)
    // 默认 false,完整版 vanjee_ros_wrapper.cpp 的同名 declare 默认 true;
    // yaml 是两版共同生效源,勿只改一处默认造成两版分叉。
    cfg.timestamp_offset_sec = declare_parameter<double>("decoder.timestamp_offset_sec", 0.0);
    cfg.azimuth_min_deg = declare_parameter<double>("decoder.azimuth_min_deg", 0.0);
    cfg.azimuth_max_deg = declare_parameter<double>("decoder.azimuth_max_deg", 360.0);

    const auto return_mode = parse_return_mode(
      declare_parameter<std::string>("decoder.return_mode", "Dual"));
    if (return_mode == drivers::ReturnMode::UNKNOWN) {
      throw std::runtime_error("decoder.return_mode 必须是 Dual 或 First 等");
    }
    cfg.return_mode = return_mode;

    if (cfg.sensor_model == drivers::SensorModel::VANJEE_750) {
      const auto ha = expand_pkg_share(
        declare_parameter<std::string>("calibration.horizontal_angle_file", ""));
      const auto va = expand_pkg_share(
        declare_parameter<std::string>("calibration.vertical_angle_file", ""));
      const auto calibration_or_error = drivers::VanjeeCalibrationConfiguration::from_files(ha, va);
      if (!calibration_or_error.has_value()) {
        throw std::runtime_error("750 标定加载失败: " + calibration_or_error.error());
      }
      calibration_ = std::make_shared<drivers::VanjeeCalibrationConfiguration>(
        calibration_or_error.value());
      RCLCPP_INFO(
        get_logger(), "750 标定已加载: %zux%zu", calibration_->rows(), calibration_->cols());
    }
  }

  void on_packet(
    std::vector<uint8_t> & packet, const drivers::connections::UdpSocket::RxMetadata & metadata)
  {
    const uint64_t receive_time_ns =
      metadata.timestamp_ns.has_value() ? *metadata.timestamp_ns : current_system_time_ns();
    last_packet_ns_ = receive_time_ns;
    if (online_ && online_->packets_pub && online_->packets_pub->get_subscription_count() > 0) {
      if (!online_->current_scan) {
        online_->current_scan = std::make_unique<nebula_msgs::msg::NebulaPackets>();
      }
      nebula_msgs::msg::NebulaPacket packet_msg{};
      packet_msg.stamp.sec = static_cast<int32_t>(receive_time_ns / 1'000'000'000ULL);
      packet_msg.stamp.nanosec = static_cast<uint32_t>(receive_time_ns % 1'000'000'000ULL);
      packet_msg.data = packet;
      if (online_->current_scan->packets.empty()) {
        online_->current_scan->header.stamp = packet_msg.stamp;
        online_->current_scan->header.frame_id = frame_id_;
      }
      online_->current_scan->packets.emplace_back(std::move(packet_msg));
    }
    decode(packet, receive_time_ns, true);
  }

  void decode(
    const std::vector<uint8_t> & packet, uint64_t receive_time_ns, bool online)
  {
    const auto result = driver_->parse_cloud_packet(packet, receive_time_ns);
    // 票 07 B4:失锁可见,与打戳开关解耦(同完整版 process_packet 口径)——
    // clock_source != 3 即 5s 节流告警,use_sensor_time=true 时 ERROR、false 时
    // WARN;不回退收包戳,时戳继续取包内(fail-visible)。
    if (result.metadata_or_error.has_value()) {
      const auto metadata = result.metadata_or_error.value();
      if (metadata.clock_source != drivers::VANJEE_CLOCK_SOURCE_PTP) {
        if (config_->use_sensor_time) {
          RCLCPP_ERROR_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "Vanjee 时钟失锁 (frame_id=%s): clock_source=%u, 期望 3 (PTP); "
            "use_sensor_time=true 打戳跟随雷达自由钟",
            frame_id_.c_str(), metadata.clock_source);
        } else {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "Vanjee 时钟失锁 (frame_id=%s): clock_source=%u, 期望 3 (PTP); "
            "当前仍取主机收包戳 (use_sensor_time=false), 失锁影响后续切换与诊断",
            frame_id_.c_str(), metadata.clock_source);
        }
      }
      // 票 07 票外加固(用户已同意):时间尺度合理性门,只在 use_sensor_time=true
      // 路径生效。复用包接收时刻避免逐包读 system_clock;仅离线 stamp=0 时于闭合帧回退一次。
      if (config_->use_sensor_time) {
        const uint64_t host_ref_ns =
          receive_time_ns != 0 ? receive_time_ns
                               : (metadata.did_scan_complete ? current_system_time_ns() : 0ULL);
        if (host_ref_ns != 0) {
          const int64_t delta_ns =
            static_cast<int64_t>(metadata.selected_scan_timestamp_ns) -
            static_cast<int64_t>(host_ref_ns);
          // 文案与完整版 vanjee_ros_wrapper.cpp 逐字一致(评审建议:跨台 grep
          // "time scale gate" 两版可统一排障);阈值共用 VANJEE_STAMP_SCALE_GATE_NS。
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
    }
    if (
      online && online_->packets_pub && result.metadata_or_error.has_value() &&
      result.metadata_or_error.value().did_scan_complete && online_->current_scan &&
      !online_->current_scan->packets.empty()) {
      online_->packets_pub->publish(std::move(online_->current_scan));
      online_->current_scan = std::make_unique<nebula_msgs::msg::NebulaPackets>();
    }
  }

  void publish_pointcloud(const drivers::NebulaPointCloudPtr & cloud, double timestamp_s)
  {
    scans_published_++;
    last_scan_ns_ = current_system_time_ns();
    const rclcpp::Time stamp(static_cast<int64_t>(timestamp_s * 1e9));

    auto publish = [&](auto msg, const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &
                         pub) {
      msg.header.stamp = stamp;
      msg.header.frame_id = frame_id_;
      pub->publish(std::move(msg));
    };

    if (vanjee_points_pub_->get_subscription_count() > 0) {
      publish(to_ros_msg(*cloud), vanjee_points_pub_);
    }
    if (aw_points_pub_ && aw_points_pub_->get_subscription_count() > 0) {
      publish(to_ros_msg(drivers::convert_point_xyzircaedt_to_point_xyzir(*cloud)), aw_points_pub_);
    }
    if (raw_pub_ && raw_pub_->get_subscription_count() > 0) {
      drivers::PointCloud<PointXYZIRT> raw;
      raw.reserve(cloud->size());
      for (const auto & p : *cloud) {
        raw.push_back(PointXYZIRT{
          p.x, p.y, p.z, static_cast<float>(p.intensity), p.channel, 0,
          static_cast<double>(p.time_stamp) * 1e-9});
      }
      publish(to_ros_msg(raw), raw_pub_);
    }
  }

  void check_liveness()
  {
    if (!launch_hw_) {
      return;  // 离线回放模式无 UDP，不检查
    }
    const auto now = current_system_time_ns();
    if (last_packet_ns_ == 0) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 10000, "尚未收到任何 UDP 包（等待雷达/检查网络与端口）");
      return;
    }
    const double since_packet_s = static_cast<double>(now - last_packet_ns_) * 1e-9;
    if (since_packet_s > 3.0) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 10000, "已 %.1f 秒未收到 UDP 包（雷达停流/断线?）",
        since_packet_s);
    }
    (void)scans_published_;  // 供调试观察，无诊断上报
  }

  bool launch_hw_{true};
  std::string frame_id_;
  std::shared_ptr<drivers::VanjeeSensorConfiguration> config_;
  std::shared_ptr<drivers::VanjeeCalibrationConfiguration> calibration_;
  std::optional<drivers::VanjeeDriver> driver_;
  std::optional<OnlineMode> online_;
  rclcpp::Subscription<nebula_msgs::msg::NebulaPackets>::SharedPtr offline_sub_;

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr vanjee_points_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr aw_points_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr raw_pub_;
  rclcpp::TimerBase::SharedPtr liveness_timer_;

  uint64_t last_packet_ns_{0};
  uint64_t last_scan_ns_{0};
  uint64_t scans_published_{0};
  int64_t last_time_scale_gate_log_ns_{0};
  std::optional<rclcpp::OnShutdownCallbackHandle> shutdown_callback_handle_;
};

}  // namespace nebula::ros

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<nebula::ros::VanjeeMinimalNode>());
  rclcpp::shutdown();
  return 0;
}
