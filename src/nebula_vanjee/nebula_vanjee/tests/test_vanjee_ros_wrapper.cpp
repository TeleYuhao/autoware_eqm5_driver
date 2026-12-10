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
// VanjeeRosWrapper 参数解析、多实例并行停机与真实 MSOP 夹具回归集成测试。

#include "nebula_vanjee/vanjee_ros_wrapper.hpp"
#include "packet_builder.hpp"
#include "real_msop_fixture.hpp"

#include <nebula_msgs/msg/nebula_packet.hpp>
#include <nebula_msgs/msg/nebula_packets.hpp>
#include <rcl_interfaces/msg/log.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstring>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace
{

using namespace nebula::drivers;
using namespace nebula::ros;
using std::chrono_literals::operator""ms;

std::string config_dir()
{
  return std::string(NEBULA_VANJEE_SOURCE_DIR) + "/config";
}

TEST(VanjeeRosWrapperTest, ProductionConfigsParse50msPollingAnd8MbBuffer)
{
  struct Case
  {
    const char * yaml;
    SensorModel model;
    const char * expected_frame_id;
  };
  const std::vector<Case> cases{
    {"Vanjee760_front.param.yaml", SensorModel::VANJEE_760, "front_lidar"},
    {"Vanjee760_rear.param.yaml", SensorModel::VANJEE_760, "rear_lidar"},
    {"Vanjee750_left.param.yaml", SensorModel::VANJEE_750, "left_lidar"},
    {"Vanjee750_right.param.yaml", SensorModel::VANJEE_750, "right_lidar"},
  };

  auto ctx = std::make_shared<rclcpp::Context>();
  ctx->init(0, nullptr);

  for (size_t i = 0; i < cases.size(); ++i) {
    const auto & c = cases[i];
    const std::string yaml_path = config_dir() + "/" + c.yaml;
    rclcpp::NodeOptions opts;
    opts.context(ctx);
    opts.arguments({"--ros-args", "--params-file", yaml_path});
    auto node = std::make_shared<rclcpp::Node>("param_check_" + std::to_string(i), opts);

    std::string frame_id, ha_file, va_file;
    const auto cfg_or_err =
      load_config_from_ros_parameters(*node, c.model, frame_id, ha_file, va_file);
    ASSERT_TRUE(cfg_or_err.has_value()) << c.yaml << ": " << cfg_or_err.error().message;
    const auto & cfg = cfg_or_err.value();

    EXPECT_EQ(frame_id, c.expected_frame_id) << c.yaml;
    EXPECT_EQ(cfg.polling_interval_ms, 50) << c.yaml;
    EXPECT_EQ(cfg.udp_socket_receive_buffer_size_bytes, 8'000'000u) << c.yaml;
    EXPECT_FALSE(node->declare_parameter<bool>("publish.debug", true)) << c.yaml;

    if (c.model == SensorModel::VANJEE_750) {
      EXPECT_TRUE(std::ifstream(ha_file).good()) << ha_file;
      EXPECT_TRUE(std::ifstream(va_file).good()) << va_file;
    }
  }

  ctx->shutdown("test done");
}

TEST(VanjeeRosWrapperTest, InvalidPollingIntervalIsRejected)
{
  auto ctx = std::make_shared<rclcpp::Context>();
  ctx->init(0, nullptr);

  rclcpp::NodeOptions opts;
  opts.context(ctx);
  opts.parameter_overrides({
    {"connection.host_ip", "127.0.0.1"},
    {"connection.sensor_ip", "192.168.10.20"},
    {"connection.data_port", int64_t{2001}},
    {"connection.polling_interval_ms", int64_t{0}},
    {"decoder.return_mode", "Dual"},
  });
  auto node = std::make_shared<rclcpp::Node>("invalid_poll_node", opts);
  std::string frame_id, ha, va;
  const auto res =
    load_config_from_ros_parameters(*node, SensorModel::VANJEE_760, frame_id, ha, va);
  ASSERT_FALSE(res.has_value());
  EXPECT_EQ(res.error().code, ConfigError::Code::PARAMETER_VALIDATION_FAILED);

  ctx->shutdown("test done");
}

TEST(VanjeeRosWrapperTest, MultiInstanceWrapperShutdownConvergesInSinglePollingWindow)
{
  auto ctx = std::make_shared<rclcpp::Context>();
  ctx->init(0, nullptr);

  std::vector<std::shared_ptr<VanjeeRosWrapper>> nodes;
  nodes.reserve(4);
  for (size_t i = 0; i < 4; ++i) {
    rclcpp::NodeOptions opts;
    opts.context(ctx);
    opts.arguments({"--ros-args", "-r", "__node:=vanjee_stop_" + std::to_string(i)});
    opts.parameter_overrides({
      {"sensor_model", "Vanjee760"},
      {"launch_hw", true},
      {"frame_id", "lidar_" + std::to_string(i)},
      {"connection.host_ip", "127.0.0.1"},
      {"connection.sensor_ip", "192.168.10.20"},
      {"connection.data_port", static_cast<int64_t>(23101 + i)},
      {"connection.polling_interval_ms", int64_t{50}},
      {"connection.udp_socket_receive_buffer_size_bytes", int64_t{8000000}},
      {"decoder.return_mode", "Dual"},
      {"publish.aw_points", false},
      {"publish.aw_points_ex", false},
      {"publish.pointcloud_raw", false},
      {"publish.packets", false},
      {"publish.debug", false},
    });
    nodes.push_back(std::make_shared<VanjeeRosWrapper>(opts));
  }

  // 确保四路接收线程均已进入 50 ms 空轮询
  std::this_thread::sleep_for(15ms);

  const auto t0 = std::chrono::steady_clock::now();
  ctx->shutdown("parallel stop test");
  nodes.clear();
  const auto elapsed = std::chrono::steady_clock::now() - t0;

  // 若四路析构串行等待 poll 超时将达 ~200 ms；并行广播停机应收敛在单倍轮询窗口量级
  const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(elapsed).count();
  EXPECT_LT(elapsed_ms, 120);
}

namespace
{
bool send_udp_packet(uint16_t port, const std::vector<uint8_t> & payload)
{
  int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0) return false;
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  addr.sin_addr.s_addr = inet_addr("127.0.0.1");
  const ssize_t sent = ::sendto(
    fd, payload.data(), payload.size(), 0, reinterpret_cast<const sockaddr *>(&addr),
    sizeof(addr));
  ::close(fd);
  return sent == static_cast<ssize_t>(payload.size());
}

rclcpp::NodeOptions make_750e_test_options(
  const std::shared_ptr<rclcpp::Context> & ctx, const std::string & node_name, bool launch_hw,
  uint16_t port)
{
  const std::string calib_dir = std::string(VANJEE_DECODERS_SOURCE_DIR) + "/calibration";
  rclcpp::NodeOptions opts;
  opts.context(ctx);
  opts.arguments({"--ros-args", "-r", "__node:=" + node_name});
  opts.parameter_overrides({
    {"sensor_model", "Vanjee750"},
    {"launch_hw", launch_hw},
    {"frame_id", "left_lidar"},
    {"connection.host_ip", "127.0.0.1"},
    {"connection.sensor_ip", "192.168.10.40"},
    {"connection.data_port", static_cast<int64_t>(port)},
    {"connection.polling_interval_ms", int64_t{20}},
    {"connection.udp_socket_receive_buffer_size_bytes", int64_t{8000000}},
    {"decoder.return_mode", "Dual"},
    {"decoder.use_sensor_time", true},
    {"decoder.timestamp_offset_sec", 0.0},
    {"calibration.horizontal_angle_file", calib_dir + "/Vanjee_750E_HA.csv"},
    {"calibration.vertical_angle_file", calib_dir + "/Vanjee_750E_VA.csv"},
    {"publish.aw_points", false},
    {"publish.aw_points_ex", false},
    {"publish.pointcloud_raw", false},
    {"publish.packets", false},
    {"publish.debug", false},
  });
  return opts;
}
}  // namespace

TEST(VanjeeRosWrapperTest, TimeScaleGateUsesPacketReceiveTimeInsteadOfSystemClock)
{
  auto ctx = std::make_shared<rclcpp::Context>();
  ctx->init(0, nullptr);

  auto wrapper = std::make_shared<VanjeeRosWrapper>(
    make_750e_test_options(ctx, "vanjee_gate_offline", false, 23202));

  rclcpp::NodeOptions helper_opts;
  helper_opts.context(ctx);
  auto helper = std::make_shared<rclcpp::Node>("gate_helper", helper_opts);

  auto pkts_pub =
    helper->create_publisher<nebula_msgs::msg::NebulaPackets>("vanjee_packets", rclcpp::SensorDataQoS());

  std::mutex mtx;
  size_t cloud_count = 0;
  std::vector<rcl_interfaces::msg::Log> logs;

  auto cloud_sub = helper->create_subscription<sensor_msgs::msg::PointCloud2>(
    "vanjee_points", rclcpp::SensorDataQoS(),
    [&](sensor_msgs::msg::PointCloud2::SharedPtr) {
      std::lock_guard lock(mtx);
      ++cloud_count;
    });
  auto log_sub = helper->create_subscription<rcl_interfaces::msg::Log>(
    "/rosout", 100, [&](rcl_interfaces::msg::Log::SharedPtr msg) {
      std::lock_guard lock(mtx);
      logs.push_back(*msg);
    });

  rclcpp::ExecutorOptions exec_opts;
  exec_opts.context = ctx;
  rclcpp::executors::SingleThreadedExecutor exec(exec_opts);
  exec.add_node(wrapper);
  exec.add_node(helper);

  const auto discover_deadline = std::chrono::steady_clock::now() + 1000ms;
  while (std::chrono::steady_clock::now() < discover_deadline &&
         (wrapper->count_subscribers("vanjee_points") == 0 ||
          pkts_pub->get_subscription_count() == 0)) {
    exec.spin_some();
    std::this_thread::sleep_for(5ms);
  }
  ASSERT_GE(wrapper->count_subscribers("vanjee_points"), 1u);
  ASSERT_GE(pkts_pub->get_subscription_count(), 1u);

  const auto packet_bytes = vanjee_test::make_closing_real_750e_msop_packet();
  auto publish_with_rx_stamp = [&](int32_t sec, uint32_t nanosec, size_t expected_clouds) {
    nebula_msgs::msg::NebulaPackets msg;
    msg.header.stamp.sec = sec;
    msg.header.stamp.nanosec = nanosec;
    nebula_msgs::msg::NebulaPacket pkt;
    pkt.stamp = msg.header.stamp;
    pkt.data = packet_bytes;
    msg.packets.push_back(std::move(pkt));
    pkts_pub->publish(msg);

    const auto deadline = std::chrono::steady_clock::now() + 1000ms;
    while (std::chrono::steady_clock::now() < deadline) {
      exec.spin_some();
      {
        std::lock_guard lock(mtx);
        if (cloud_count >= expected_clouds) break;
      }
      std::this_thread::sleep_for(5ms);
    }
    // 再多 spin 几次收集 /rosout 异步日志
    for (int i = 0; i < 10; ++i) {
      exec.spin_some();
      std::this_thread::sleep_for(2ms);
    }
  };

  // 子用例 A：收包时刻与包内设备戳（5963.219999995 s）仅差 40 ms（< 5 s 门限），
  // 复用收包时刻时不应对历史夹具误报 time scale gate
  publish_with_rx_stamp(5963, 259999995u, 1u);
  {
    std::lock_guard lock(mtx);
    ASSERT_EQ(cloud_count, 1u);
    for (const auto & log : logs) {
      EXPECT_EQ(log.msg.find("Vanjee time scale gate"), std::string::npos)
        << "不应把历史回放/内核收包戳与系统当前钟比较而误报: " << log.msg;
    }
  }

  // 子用例 B：收包时刻相对包内戳偏移 37 s（> 5 s 门限），必须触发 time scale gate ERROR
  publish_with_rx_stamp(5963 + 37, 219999995u, 2u);
  {
    std::lock_guard lock(mtx);
    ASSERT_EQ(cloud_count, 2u);
    bool saw_gate = false;
    for (const auto & log : logs) {
      if (
        log.level == rcl_interfaces::msg::Log::ERROR &&
        log.msg.find("Vanjee time scale gate") != std::string::npos) {
        saw_gate = true;
      }
    }
    EXPECT_TRUE(saw_gate);
  }

  ctx->shutdown("test done");
}

TEST(VanjeeRosWrapperTest, RealMsopLoopbackPublishesExactCloudAndTimeScaleGate)
{
  auto ctx = std::make_shared<rclcpp::Context>();
  ctx->init(0, nullptr);

  constexpr uint16_t k_port = 23201;
  auto wrapper = std::make_shared<VanjeeRosWrapper>(
    make_750e_test_options(ctx, "vanjee_real_msop_loopback", true, k_port));

  // 关闭 publish.debug 时不应在 ROS 图中暴露调试耗时话题
  EXPECT_EQ(wrapper->count_publishers("debug/receive_duration_ms"), 0u);
  EXPECT_EQ(wrapper->count_publishers("debug/decode_duration_ms"), 0u);
  EXPECT_EQ(wrapper->count_publishers("debug/publish_duration_ms"), 0u);

  rclcpp::NodeOptions sub_opts;
  sub_opts.context(ctx);
  auto observer = std::make_shared<rclcpp::Node>("msop_observer", sub_opts);

  std::mutex mtx;
  sensor_msgs::msg::PointCloud2::SharedPtr received_cloud;
  std::vector<rcl_interfaces::msg::Log> logs;

  auto cloud_sub = observer->create_subscription<sensor_msgs::msg::PointCloud2>(
    "vanjee_points", rclcpp::SensorDataQoS(),
    [&](sensor_msgs::msg::PointCloud2::SharedPtr msg) {
      std::lock_guard lock(mtx);
      received_cloud = std::move(msg);
    });
  auto log_sub = observer->create_subscription<rcl_interfaces::msg::Log>(
    "/rosout", 100, [&](rcl_interfaces::msg::Log::SharedPtr msg) {
      std::lock_guard lock(mtx);
      logs.push_back(*msg);
    });

  rclcpp::ExecutorOptions exec_opts;
  exec_opts.context = ctx;
  rclcpp::executors::SingleThreadedExecutor exec(exec_opts);
  exec.add_node(wrapper);
  exec.add_node(observer);

  // 等待发布/订阅发现完成后再注入真实 MSOP 夹具包
  const auto discover_deadline = std::chrono::steady_clock::now() + 1000ms;
  while (std::chrono::steady_clock::now() < discover_deadline &&
         wrapper->count_subscribers("vanjee_points") == 0) {
    exec.spin_some();
    std::this_thread::sleep_for(5ms);
  }
  ASSERT_GE(wrapper->count_subscribers("vanjee_points"), 1u);

  const auto packet = vanjee_test::make_closing_real_750e_msop_packet();
  ASSERT_TRUE(send_udp_packet(k_port, packet));

  const auto wait_deadline = std::chrono::steady_clock::now() + 1000ms;
  while (std::chrono::steady_clock::now() < wait_deadline) {
    exec.spin_some();
    {
      std::lock_guard lock(mtx);
      if (received_cloud) {
        bool has_gate_log = false;
        for (const auto & log : logs) {
          if (log.msg.find("Vanjee time scale gate") != std::string::npos) {
            has_gate_log = true;
            break;
          }
        }
        if (has_gate_log) break;
      }
    }
    std::this_thread::sleep_for(5ms);
  }

  // 与独立解码参考输出逐点比对
  auto ref_cfg = std::make_shared<VanjeeSensorConfiguration>(
    vanjee_test::make_config(SensorModel::VANJEE_750));
  const auto calib_or_err = VanjeeCalibrationConfiguration::from_files(
    std::string(VANJEE_DECODERS_SOURCE_DIR) + "/calibration/Vanjee_750E_HA.csv",
    std::string(VANJEE_DECODERS_SOURCE_DIR) + "/calibration/Vanjee_750E_VA.csv");
  ASSERT_TRUE(calib_or_err.has_value());
  NebulaPointCloudPtr ref_cloud;
  double ref_stamp_s = 0.0;
  VanjeeDriver ref_driver(
    ref_cfg, std::make_shared<VanjeeCalibrationConfiguration>(calib_or_err.value()),
    [&](const NebulaPointCloudPtr & cloud, double stamp_s) {
      ref_cloud = cloud;
      ref_stamp_s = stamp_s;
    });
  ASSERT_TRUE(ref_driver.parse_cloud_packet(packet, 0).metadata_or_error.has_value());
  ASSERT_NE(ref_cloud, nullptr);

  std::lock_guard lock(mtx);
  ASSERT_NE(received_cloud, nullptr);
  EXPECT_EQ(received_cloud->header.stamp.sec, 5963);
  EXPECT_EQ(received_cloud->header.stamp.nanosec, 219999995u);
  EXPECT_NEAR(ref_stamp_s, 5963.219999995, 1e-9);
  EXPECT_EQ(received_cloud->width, ref_cloud->size());
  EXPECT_EQ(received_cloud->point_step, sizeof(NebulaPoint));
  ASSERT_EQ(received_cloud->data.size(), ref_cloud->size() * sizeof(NebulaPoint));
  EXPECT_EQ(
    std::memcmp(received_cloud->data.data(), ref_cloud->data(), received_cloud->data.size()), 0);

  bool saw_time_scale_gate_error = false;
  for (const auto & log : logs) {
    if (
      log.level == rcl_interfaces::msg::Log::ERROR &&
      log.msg.find("Vanjee time scale gate") != std::string::npos) {
      saw_time_scale_gate_error = true;
    }
  }
  EXPECT_TRUE(saw_time_scale_gate_error);

  ctx->shutdown("test done");
}

namespace
{
class TestableVanjeeRosWrapper : public VanjeeRosWrapper
{
public:
  using VanjeeRosWrapper::VanjeeRosWrapper;

  void inject_rx_packet(
    std::vector<uint8_t> packet, const connections::UdpSocket::RxMetadata & metadata)
  {
    receive_cloud_packet_callback(packet, metadata);
  }
};
}  // namespace

TEST(VanjeeRosWrapperTest, KernelTimestampUsedForPacketsCloudAndScaleGate)
{
  auto ctx = std::make_shared<rclcpp::Context>();
  ctx->init(0, nullptr);

  // use_sensor_time=false + publish.packets=true: 验证内核收包戳直接透传到 vanjee_packets 与点云戳，
  // use_sensor_time=true: 验证内核收包戳被合理性门复用而不因 system_clock 回退误报
  auto opts_host = make_750e_test_options(ctx, "vanjee_kernel_ts_host", true, 23203);
  std::vector<rclcpp::Parameter> overrides = opts_host.parameter_overrides();
  for (auto & p : overrides) {
    if (p.get_name() == "decoder.use_sensor_time") {
      p = rclcpp::Parameter("decoder.use_sensor_time", false);
    } else if (p.get_name() == "publish.packets") {
      p = rclcpp::Parameter("publish.packets", true);
    }
  }
  opts_host.parameter_overrides(overrides);
  auto wrapper_host = std::make_shared<TestableVanjeeRosWrapper>(opts_host);

  auto opts_sensor = make_750e_test_options(ctx, "vanjee_kernel_ts_sensor", true, 23204);
  auto wrapper_sensor = std::make_shared<TestableVanjeeRosWrapper>(opts_sensor);

  rclcpp::NodeOptions sub_opts;
  sub_opts.context(ctx);
  auto observer = std::make_shared<rclcpp::Node>("kernel_ts_observer", sub_opts);

  std::mutex mtx;
  sensor_msgs::msg::PointCloud2::SharedPtr host_cloud;
  sensor_msgs::msg::PointCloud2::SharedPtr sensor_cloud;
  nebula_msgs::msg::NebulaPackets::SharedPtr rx_packets;
  std::vector<rcl_interfaces::msg::Log> logs;

  // 两个 wrapper 均发布到 vanjee_points，按回调点云头时间戳区分主机收包戳与设备采集戳
  auto cloud_sub = observer->create_subscription<sensor_msgs::msg::PointCloud2>(
    "vanjee_points", rclcpp::SensorDataQoS(),
    [&](sensor_msgs::msg::PointCloud2::SharedPtr msg) {
      std::lock_guard lock(mtx);
      if (msg->header.stamp.sec == 5963 && msg->header.stamp.nanosec == 259999995u) {
        host_cloud = msg;
      } else if (msg->header.stamp.sec == 5963 && msg->header.stamp.nanosec == 219999995u) {
        sensor_cloud = msg;
      }
    });
  auto pkts_sub = observer->create_subscription<nebula_msgs::msg::NebulaPackets>(
    "vanjee_packets", rclcpp::SensorDataQoS(),
    [&](nebula_msgs::msg::NebulaPackets::SharedPtr msg) {
      std::lock_guard lock(mtx);
      rx_packets = std::move(msg);
    });
  auto log_sub = observer->create_subscription<rcl_interfaces::msg::Log>(
    "/rosout", 100, [&](rcl_interfaces::msg::Log::SharedPtr msg) {
      std::lock_guard lock(mtx);
      logs.push_back(*msg);
    });

  rclcpp::ExecutorOptions exec_opts;
  exec_opts.context = ctx;
  rclcpp::executors::SingleThreadedExecutor exec(exec_opts);
  exec.add_node(wrapper_host);
  exec.add_node(wrapper_sensor);
  exec.add_node(observer);

  const auto discover_deadline = std::chrono::steady_clock::now() + 1000ms;
  while (std::chrono::steady_clock::now() < discover_deadline &&
         (wrapper_host->count_subscribers("vanjee_points") == 0 ||
          wrapper_host->count_subscribers("vanjee_packets") == 0 ||
          wrapper_sensor->count_subscribers("vanjee_points") == 0)) {
    exec.spin_some();
    std::this_thread::sleep_for(5ms);
  }
  ASSERT_GE(wrapper_host->count_subscribers("vanjee_points"), 1u);
  ASSERT_GE(wrapper_host->count_subscribers("vanjee_packets"), 1u);

  connections::UdpSocket::RxMetadata meta{};
  meta.timestamp_ns = 5'963'259'999'995ULL;  // 距包内戳 40 ms 的历史内核收包戳
  const auto pkt = vanjee_test::make_closing_real_750e_msop_packet();

  wrapper_host->inject_rx_packet(pkt, meta);
  wrapper_sensor->inject_rx_packet(pkt, meta);

  const auto wait_deadline = std::chrono::steady_clock::now() + 1000ms;
  while (std::chrono::steady_clock::now() < wait_deadline) {
    exec.spin_some();
    {
      std::lock_guard lock(mtx);
      if (host_cloud && sensor_cloud && rx_packets) break;
    }
    std::this_thread::sleep_for(5ms);
  }
  for (int i = 0; i < 10; ++i) {
    exec.spin_some();
    std::this_thread::sleep_for(2ms);
  }

  std::lock_guard lock(mtx);
  ASSERT_NE(host_cloud, nullptr);
  ASSERT_NE(sensor_cloud, nullptr);
  ASSERT_NE(rx_packets, nullptr);
  ASSERT_EQ(rx_packets->packets.size(), 1u);
  EXPECT_EQ(rx_packets->packets[0].stamp.sec, 5963);
  EXPECT_EQ(rx_packets->packets[0].stamp.nanosec, 259999995u);
  EXPECT_EQ(host_cloud->header.stamp.sec, 5963);
  EXPECT_EQ(host_cloud->header.stamp.nanosec, 259999995u);
  EXPECT_EQ(sensor_cloud->header.stamp.sec, 5963);
  EXPECT_EQ(sensor_cloud->header.stamp.nanosec, 219999995u);
  for (const auto & log : logs) {
    EXPECT_EQ(log.msg.find("Vanjee time scale gate"), std::string::npos)
      << "内核收包戳存在时不应触发假阳性 time scale gate: " << log.msg;
  }

  ctx->shutdown("test done");
}

}  // namespace
