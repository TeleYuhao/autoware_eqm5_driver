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
#include "nebula_vanjee/vanjee_wrapper_utils.hpp"
#include "packet_builder.hpp"
#include "real_msop_fixture.hpp"

#include <nebula_core_ros/point_cloud_conversions.hpp>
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
    EXPECT_FALSE(node->declare_parameter<bool>("publish.aw_points", true)) << c.yaml;
    EXPECT_FALSE(node->declare_parameter<bool>("publish.aw_points_ex", true)) << c.yaml;
    EXPECT_FALSE(node->declare_parameter<bool>("publish.pointcloud_raw", true)) << c.yaml;
    EXPECT_FALSE(node->declare_parameter<bool>("publish.packets", true)) << c.yaml;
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

TEST(VanjeeRosWrapperTest, ProductionConfigSuppressesOptionalTopicsInGraph)
{
  auto ctx = std::make_shared<rclcpp::Context>();
  ctx->init(0, nullptr);

  const std::string yaml_path = config_dir() + "/Vanjee750_left.param.yaml";
  rclcpp::NodeOptions opts;
  opts.context(ctx);
  opts.arguments({"--ros-args", "--params-file", yaml_path, "-r", "__node:=vanjee_prod_graph"});
  // 离线模式避免在本机绑定实车 IP 192.168.10.88，仅测发布开关与 ROS 图广告行为
  opts.parameter_overrides({{"launch_hw", false}});
  auto wrapper = std::make_shared<VanjeeRosWrapper>(opts);

  EXPECT_EQ(wrapper->count_publishers("vanjee_points"), 1u);
  EXPECT_EQ(wrapper->count_publishers("aw_points"), 0u);
  EXPECT_EQ(wrapper->count_publishers("aw_points_ex"), 0u);
  EXPECT_EQ(wrapper->count_publishers("pointcloud_raw"), 0u);
  EXPECT_EQ(wrapper->count_publishers("vanjee_packets"), 0u);
  EXPECT_EQ(wrapper->count_publishers("debug/receive_duration_ms"), 0u);

  ctx->shutdown("test done");
}

TEST(VanjeeRosWrapperTest, SubscriptionGatingCoversIntraProcessAndDdsSubscribers)
{
  auto ctx = std::make_shared<rclcpp::Context>();
  ctx->init(0, nullptr);

  // 1) PointCloudPublisher 抽象接口：零订阅拦截 + 进程内订阅计数识别
  {
    rclcpp::NodeOptions pub_opts;
    pub_opts.context(ctx).use_intra_process_comms(true);
    auto pub_node = std::make_shared<rclcpp::Node>("pc_pub_gate_node", pub_opts);
    auto pc_pub = make_vanjee_points_publisher(pub_node.get(), "test_gate_points", rclcpp::SensorDataQoS());

    EXPECT_EQ(pc_pub->get_subscription_count(), 0u);
    EXPECT_EQ(pc_pub->get_intra_process_subscription_count(), 0u);
    EXPECT_FALSE(pc_pub->has_subscribers());

    rclcpp::NodeOptions intra_opts;
    intra_opts.context(ctx).use_intra_process_comms(true);
    auto intra_node = std::make_shared<rclcpp::Node>("pc_intra_sub_node", intra_opts);
    auto intra_sub = intra_node->create_subscription<sensor_msgs::msg::PointCloud2>(
      "test_gate_points", rclcpp::SensorDataQoS(),
      [](sensor_msgs::msg::PointCloud2::UniquePtr) {});

    EXPECT_GE(pc_pub->get_intra_process_subscription_count(), 1u);
    EXPECT_TRUE(pc_pub->has_subscribers());
    (void)intra_sub;
  }

  // 2) VanjeeRosWrapper 全话题订阅门控：零订阅不拷包，进程内订阅放行全 5 类话题
  auto opts = make_750e_test_options(ctx, "vanjee_gating_wrapper", true, 23205);
  auto overrides = opts.parameter_overrides();
  for (auto & p : overrides) {
    if (p.get_name() == "publish.aw_points" || p.get_name() == "publish.aw_points_ex" ||
        p.get_name() == "publish.pointcloud_raw" || p.get_name() == "publish.packets") {
      p = rclcpp::Parameter(p.get_name(), true);
    }
  }
  opts.parameter_overrides(overrides);
  auto wrapper = std::make_shared<TestableVanjeeRosWrapper>(opts);

  connections::UdpSocket::RxMetadata meta{};
  meta.timestamp_ns = 5'963'259'999'995ULL;
  const auto pkt = vanjee_test::make_closing_real_750e_msop_packet();

  // 零订阅时注入第一包：不得缓存到 current_scan_packets_msg
  wrapper->inject_rx_packet(pkt, meta);

  rclcpp::NodeOptions intra_sub_opts;
  intra_sub_opts.context(ctx).use_intra_process_comms(true);
  auto intra_sub_node = std::make_shared<rclcpp::Node>("intra_gating_observer", intra_sub_opts);

  std::mutex mtx;
  size_t vanjee_cnt = 0;
  size_t aw_cnt = 0;
  size_t aw_ex_cnt = 0;
  size_t raw_cnt = 0;
  size_t pkts_msg_cnt = 0;
  size_t pkts_inner_cnt = 0;
  std::vector<std::string> raw_field_names;

  auto sub_vanjee = intra_sub_node->create_subscription<sensor_msgs::msg::PointCloud2>(
    "vanjee_points", rclcpp::SensorDataQoS(),
    [&](sensor_msgs::msg::PointCloud2::UniquePtr) {
      std::lock_guard lock(mtx);
      ++vanjee_cnt;
    });
  auto sub_aw = intra_sub_node->create_subscription<sensor_msgs::msg::PointCloud2>(
    "aw_points", rclcpp::SensorDataQoS(),
    [&](sensor_msgs::msg::PointCloud2::UniquePtr) {
      std::lock_guard lock(mtx);
      ++aw_cnt;
    });
  auto sub_aw_ex = intra_sub_node->create_subscription<sensor_msgs::msg::PointCloud2>(
    "aw_points_ex", rclcpp::SensorDataQoS(),
    [&](sensor_msgs::msg::PointCloud2::UniquePtr) {
      std::lock_guard lock(mtx);
      ++aw_ex_cnt;
    });
  auto sub_raw = intra_sub_node->create_subscription<sensor_msgs::msg::PointCloud2>(
    "pointcloud_raw", rclcpp::SensorDataQoS(),
    [&](sensor_msgs::msg::PointCloud2::UniquePtr msg) {
      std::lock_guard lock(mtx);
      ++raw_cnt;
      raw_field_names.clear();
      for (const auto & f : msg->fields) {
        raw_field_names.push_back(f.name);
      }
    });
  auto sub_pkts = intra_sub_node->create_subscription<nebula_msgs::msg::NebulaPackets>(
    "vanjee_packets", rclcpp::SensorDataQoS(),
    [&](nebula_msgs::msg::NebulaPackets::UniquePtr msg) {
      std::lock_guard lock(mtx);
      ++pkts_msg_cnt;
      pkts_inner_cnt = msg->packets.size();
    });

  rclcpp::ExecutorOptions exec_opts;
  exec_opts.context = ctx;
  rclcpp::executors::SingleThreadedExecutor exec(exec_opts);
  exec.add_node(wrapper);
  exec.add_node(intra_sub_node);

  // 不等待 DDS 发现超时，直接依靠进程内订阅匹配后注入第二包
  wrapper->inject_rx_packet(pkt, meta);

  const auto deadline = std::chrono::steady_clock::now() + 1000ms;
  while (std::chrono::steady_clock::now() < deadline) {
    exec.spin_some();
    {
      std::lock_guard lock(mtx);
      if (vanjee_cnt >= 1 && aw_cnt >= 1 && aw_ex_cnt >= 1 && raw_cnt >= 1 && pkts_msg_cnt >= 1) {
        break;
      }
    }
    std::this_thread::sleep_for(5ms);
  }

  {
    std::lock_guard lock(mtx);
    EXPECT_EQ(vanjee_cnt, 1u);
    EXPECT_EQ(aw_cnt, 1u);
    EXPECT_EQ(aw_ex_cnt, 1u);
    EXPECT_EQ(raw_cnt, 1u);
    EXPECT_EQ(pkts_msg_cnt, 1u);
    // 仅含第二包，证明零订阅期间第一包未执行包拷贝缓存
    EXPECT_EQ(pkts_inner_cnt, 1u);
    EXPECT_EQ(
      raw_field_names,
      (std::vector<std::string>{"x", "y", "z", "intensity", "ring", "timestamp"}));
  }

  // 3) 跨进程 DDS 订阅者同样放行
  rclcpp::NodeOptions dds_sub_opts;
  dds_sub_opts.context(ctx).use_intra_process_comms(false);
  auto dds_sub_node = std::make_shared<rclcpp::Node>("dds_gating_observer", dds_sub_opts);
  size_t dds_vanjee_cnt = 0;
  auto sub_dds = dds_sub_node->create_subscription<sensor_msgs::msg::PointCloud2>(
    "vanjee_points", rclcpp::SensorDataQoS(),
    [&](sensor_msgs::msg::PointCloud2::SharedPtr) {
      std::lock_guard lock(mtx);
      ++dds_vanjee_cnt;
    });
  exec.add_node(dds_sub_node);

  const auto dds_discover = std::chrono::steady_clock::now() + 1000ms;
  while (std::chrono::steady_clock::now() < dds_discover &&
         wrapper->count_subscribers("vanjee_points") < 2u) {
    exec.spin_some();
    std::this_thread::sleep_for(5ms);
  }
  wrapper->inject_rx_packet(pkt, meta);
  const auto dds_wait = std::chrono::steady_clock::now() + 1000ms;
  while (std::chrono::steady_clock::now() < dds_wait) {
    exec.spin_some();
    {
      std::lock_guard lock(mtx);
      if (dds_vanjee_cnt >= 1u) break;
    }
    std::this_thread::sleep_for(5ms);
  }
  {
    std::lock_guard lock(mtx);
    EXPECT_GE(dds_vanjee_cnt, 1u);
  }

  ctx->shutdown("test done");
}

TEST(VanjeeRosWrapperTest, OfflineMultiInstanceConcurrentPlaybackInMtExecutor)
{
  auto ctx = std::make_shared<rclcpp::Context>();
  ctx->init(0, nullptr);

  struct InstanceSpec
  {
    const char * name;
    const char * ns;
    const char * yaml;
    const char * expected_frame_id;
    std::vector<uint8_t> packet;
    uint32_t stamp_sec;
    uint32_t stamp_nsec;
  };

  auto make_760_closing_pkt = [](uint32_t sec, uint32_t nsec) {
    vanjee_test::HeaderSpec spec{};
    spec.lidar_type = 0x0201;
    spec.pkt_id = 1;
    spec.total_pkt_num = 1;
    spec.rpm = 30000;
    spec.clock_source = 3;
    spec.timestamp_s = sec;
    spec.timestamp_ns = nsec;
    return vanjee_test::make_760_v1_1_packet(spec, [](uint16_t ch) {
      return std::make_tuple<uint16_t, uint8_t, uint8_t>(5000 + ch, 50, 0);
    });
  };
  const auto pkt_750e = vanjee_test::make_closing_real_750e_msop_packet();

  const std::vector<InstanceSpec> specs{
    {"vanjee_front", "/sensing/lidar/front", "Vanjee760_front.param.yaml", "front_lidar",
     make_760_closing_pkt(5963u, 111000000u), 5963u, 111000000u},
    {"vanjee_rear", "/sensing/lidar/rear", "Vanjee760_rear.param.yaml", "rear_lidar",
     make_760_closing_pkt(5963u, 222000000u), 5963u, 222000000u},
    {"vanjee_left", "/sensing/lidar/left", "Vanjee750_left.param.yaml", "left_lidar",
     pkt_750e, 5963u, 219999995u},
    {"vanjee_right", "/sensing/lidar/right", "Vanjee750_right.param.yaml", "right_lidar",
     pkt_750e, 5963u, 219999995u},
  };

  std::vector<std::shared_ptr<VanjeeRosWrapper>> wrappers;
  wrappers.reserve(specs.size());
  for (const auto & s : specs) {
    rclcpp::NodeOptions opts;
    opts.context(ctx);
    opts.arguments({
      "--ros-args",
      "--params-file", config_dir() + "/" + s.yaml,
      "-r", std::string("__node:=") + s.name,
      "-r", std::string("__ns:=") + s.ns,
      "-r", "vanjee_points:=pointcloud_raw_ex",
    });
    opts.parameter_overrides({{"launch_hw", false}});
    wrappers.push_back(std::make_shared<VanjeeRosWrapper>(opts));
  }

  rclcpp::NodeOptions helper_opts;
  helper_opts.context(ctx).use_intra_process_comms(true);
  auto helper = std::make_shared<rclcpp::Node>("offline_mt_helper", helper_opts);

  std::mutex mtx;
  std::vector<sensor_msgs::msg::PointCloud2::UniquePtr> clouds(specs.size());
  std::vector<rclcpp::Publisher<nebula_msgs::msg::NebulaPackets>::SharedPtr> pubs;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr> subs;
  for (size_t i = 0; i < specs.size(); ++i) {
    const std::string pkt_topic = std::string(specs[i].ns) + "/vanjee_packets";
    const std::string cloud_topic = std::string(specs[i].ns) + "/pointcloud_raw_ex";
    pubs.push_back(
      helper->create_publisher<nebula_msgs::msg::NebulaPackets>(pkt_topic, rclcpp::SensorDataQoS()));
    subs.push_back(helper->create_subscription<sensor_msgs::msg::PointCloud2>(
      cloud_topic, rclcpp::SensorDataQoS(),
      [&, i](sensor_msgs::msg::PointCloud2::UniquePtr msg) {
        std::lock_guard lock(mtx);
        clouds[i] = std::move(msg);
      }));
  }

  rclcpp::ExecutorOptions exec_opts;
  exec_opts.context = ctx;
  rclcpp::executors::MultiThreadedExecutor exec(exec_opts, 4);
  for (const auto & w : wrappers) {
    exec.add_node(w);
  }
  exec.add_node(helper);
  std::thread spin_thread([&exec]() { exec.spin(); });

  // 等待 4 路离线订阅器与容器内点云订阅匹配就绪
  const auto ready_deadline = std::chrono::steady_clock::now() + 1500ms;
  while (std::chrono::steady_clock::now() < ready_deadline) {
    bool all_ready = true;
    for (size_t i = 0; i < specs.size(); ++i) {
      if (pubs[i]->get_subscription_count() == 0 &&
          pubs[i]->get_intra_process_subscription_count() == 0) {
        all_ready = false;
        break;
      }
    }
    if (all_ready) break;
    std::this_thread::sleep_for(5ms);
  }

  // 四路并发投递离线数据包
  std::vector<std::thread> senders;
  senders.reserve(specs.size());
  for (size_t i = 0; i < specs.size(); ++i) {
    senders.emplace_back([&, i]() {
      nebula_msgs::msg::NebulaPackets msg;
      msg.header.stamp.sec = static_cast<int32_t>(specs[i].stamp_sec);
      msg.header.stamp.nanosec = specs[i].stamp_nsec;
      nebula_msgs::msg::NebulaPacket pkt;
      pkt.stamp = msg.header.stamp;
      pkt.data = specs[i].packet;
      msg.packets.push_back(std::move(pkt));
      pubs[i]->publish(msg);
    });
  }
  for (auto & t : senders) {
    t.join();
  }

  const auto wait_deadline = std::chrono::steady_clock::now() + 2000ms;
  while (std::chrono::steady_clock::now() < wait_deadline) {
    bool all_got = true;
    {
      std::lock_guard lock(mtx);
      for (const auto & c : clouds) {
        if (!c) {
          all_got = false;
          break;
        }
      }
    }
    if (all_got) break;
    std::this_thread::sleep_for(5ms);
  }

  {
    std::lock_guard lock(mtx);
    for (size_t i = 0; i < specs.size(); ++i) {
      ASSERT_NE(clouds[i], nullptr) << specs[i].name;
      EXPECT_EQ(clouds[i]->header.frame_id, specs[i].expected_frame_id) << specs[i].name;
      EXPECT_EQ(static_cast<uint32_t>(clouds[i]->header.stamp.sec), specs[i].stamp_sec);
      EXPECT_EQ(clouds[i]->header.stamp.nanosec, specs[i].stamp_nsec);
      EXPECT_GT(clouds[i]->width, 0u);
    }
  }

  exec.cancel();
  ctx->shutdown("offline mt playback done");
  spin_thread.join();
  wrappers.clear();
}

TEST(VanjeeRosWrapperTest, MultiThreadedContainerOnlineShutdownConvergesInSinglePollWindow)
{
  auto ctx = std::make_shared<rclcpp::Context>();
  ctx->init(0, nullptr);

  const std::vector<const char *> namespaces{
    "/sensing/lidar/front", "/sensing/lidar/rear", "/sensing/lidar/left", "/sensing/lidar/right"};
  std::vector<std::shared_ptr<VanjeeRosWrapper>> wrappers;
  wrappers.reserve(4);
  for (size_t i = 0; i < 4; ++i) {
    rclcpp::NodeOptions opts;
    opts.context(ctx);
    opts.arguments({
      "--ros-args",
      "-r", "__node:=vanjee_mt_" + std::to_string(i),
      "-r", std::string("__ns:=") + namespaces[i],
      "-r", "vanjee_points:=pointcloud_raw_ex",
    });
    opts.parameter_overrides({
      {"sensor_model", "Vanjee760"},
      {"launch_hw", true},
      {"frame_id", "lidar_" + std::to_string(i)},
      {"connection.host_ip", "127.0.0.1"},
      {"connection.sensor_ip", "192.168.10.20"},
      {"connection.data_port", static_cast<int64_t>(23301 + i)},
      {"connection.polling_interval_ms", int64_t{50}},
      {"connection.udp_socket_receive_buffer_size_bytes", int64_t{8000000}},
      {"decoder.return_mode", "Dual"},
      {"publish.aw_points", false},
      {"publish.aw_points_ex", false},
      {"publish.pointcloud_raw", false},
      {"publish.packets", false},
      {"publish.debug", false},
    });
    wrappers.push_back(std::make_shared<VanjeeRosWrapper>(opts));
  }

  rclcpp::ExecutorOptions exec_opts;
  exec_opts.context = ctx;
  rclcpp::executors::MultiThreadedExecutor exec(exec_opts, 4);
  for (const auto & w : wrappers) {
    exec.add_node(w);
  }
  std::thread spin_thread([&exec]() { exec.spin(); });

  std::this_thread::sleep_for(20ms);

  const auto t0 = std::chrono::steady_clock::now();
  exec.cancel();
  ctx->shutdown("mt container shutdown");
  spin_thread.join();
  wrappers.clear();
  const auto elapsed_ms =
    std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0)
      .count();
  EXPECT_LT(elapsed_ms, 120);
}

namespace
{
void expect_pointcloud2_exact_eq(
  const sensor_msgs::msg::PointCloud2 & actual, const sensor_msgs::msg::PointCloud2 & expected)
{
  EXPECT_EQ(actual.header.stamp.sec, expected.header.stamp.sec);
  EXPECT_EQ(actual.header.stamp.nanosec, expected.header.stamp.nanosec);
  EXPECT_EQ(actual.header.frame_id, expected.header.frame_id);
  EXPECT_EQ(actual.height, expected.height);
  EXPECT_EQ(actual.width, expected.width);
  EXPECT_EQ(actual.point_step, expected.point_step);
  EXPECT_EQ(actual.row_step, expected.row_step);
  EXPECT_EQ(actual.is_bigendian, expected.is_bigendian);
  EXPECT_EQ(actual.is_dense, expected.is_dense);
  ASSERT_EQ(actual.fields.size(), expected.fields.size());
  for (size_t i = 0; i < expected.fields.size(); ++i) {
    EXPECT_EQ(actual.fields[i].name, expected.fields[i].name) << "field " << i;
    EXPECT_EQ(actual.fields[i].offset, expected.fields[i].offset) << "field " << i;
    EXPECT_EQ(actual.fields[i].datatype, expected.fields[i].datatype) << "field " << i;
    EXPECT_EQ(actual.fields[i].count, expected.fields[i].count) << "field " << i;
  }
  ASSERT_EQ(actual.data.size(), expected.data.size());
  if (!expected.data.empty()) {
    EXPECT_EQ(std::memcmp(actual.data.data(), expected.data.data(), expected.data.size()), 0);
  }
}

std::pair<NebulaPointCloudPtr, double> decode_real_750e_reference(
  const std::vector<uint8_t> & packet)
{
  auto ref_cfg = std::make_shared<VanjeeSensorConfiguration>(
    vanjee_test::make_config(SensorModel::VANJEE_750));
  const auto calib_or_err = VanjeeCalibrationConfiguration::from_files(
    std::string(VANJEE_DECODERS_SOURCE_DIR) + "/calibration/Vanjee_750E_HA.csv",
    std::string(VANJEE_DECODERS_SOURCE_DIR) + "/calibration/Vanjee_750E_VA.csv");
  if (!calib_or_err.has_value()) {
    ADD_FAILURE() << "750E calibration load failed: " << calib_or_err.error();
    return {nullptr, 0.0};
  }
  NebulaPointCloudPtr ref_cloud;
  double ref_stamp_s = 0.0;
  VanjeeDriver ref_driver(
    ref_cfg, std::make_shared<VanjeeCalibrationConfiguration>(calib_or_err.value()),
    [&](const NebulaPointCloudPtr & cloud, double stamp_s) {
      ref_cloud = cloud;
      ref_stamp_s = stamp_s;
    });
  const auto res = ref_driver.parse_cloud_packet(packet, 0);
  if (!res.metadata_or_error.has_value()) {
    ADD_FAILURE() << "750E reference decode failed";
    return {nullptr, 0.0};
  }
  return {ref_cloud, ref_stamp_s};
}
}  // namespace

TEST(VanjeeRosWrapperTest, PointCloudPublisherDirectFillMatchesReferenceAndGatesEmptySub)
{
  const auto packet = vanjee_test::make_closing_real_750e_msop_packet();
  const auto [ref_cloud, ref_stamp_s] = decode_real_750e_reference(packet);
  ASSERT_NE(ref_cloud, nullptr);
  ASSERT_GT(ref_cloud->size(), 0u);

  const rclcpp::Time expected_stamp(static_cast<int64_t>(ref_stamp_s * 1e9));
  auto expected_msg = nebula::ros::to_ros_msg(*ref_cloud);
  expected_msg.header.stamp = expected_stamp;
  expected_msg.header.frame_id = "left_lidar";

  auto ctx = std::make_shared<rclcpp::Context>();
  ctx->init(0, nullptr);

  rclcpp::NodeOptions pub_opts;
  pub_opts.context(ctx).use_intra_process_comms(true);
  auto pub_node = std::make_shared<rclcpp::Node>("direct_fill_pub_node", pub_opts);
  auto pc_pub =
    make_vanjee_points_publisher(pub_node.get(), "direct_fill_points", rclcpp::SensorDataQoS());

  // 零订阅门控拦截：has_subscribers()==false 时不分配也不触发填充，空 FillFn 返回 false
  ASSERT_FALSE(pc_pub->has_subscribers());
  EXPECT_FALSE(pc_pub->publish_direct(PointCloudPublisher::FillFn{}));

  size_t fill_calls = 0;
  if (pc_pub->has_subscribers()) {
    pc_pub->publish_direct([&](sensor_msgs::msg::PointCloud2 &) { ++fill_calls; });
  }
  EXPECT_EQ(fill_calls, 0u);

  // 挂载进程内订阅者后，单次 publish_direct 应恰好调用一次填充回调并逐字节匹配参考输出
  rclcpp::NodeOptions sub_opts;
  sub_opts.context(ctx).use_intra_process_comms(true);
  auto sub_node = std::make_shared<rclcpp::Node>("direct_fill_sub_node", sub_opts);

  std::mutex mtx;
  sensor_msgs::msg::PointCloud2::UniquePtr received_msg;
  auto sub = sub_node->create_subscription<sensor_msgs::msg::PointCloud2>(
    "direct_fill_points", rclcpp::SensorDataQoS(),
    [&](sensor_msgs::msg::PointCloud2::UniquePtr msg) {
      std::lock_guard lock(mtx);
      received_msg = std::move(msg);
    });

  ASSERT_TRUE(pc_pub->has_subscribers());
  const bool published = pc_pub->publish_direct([&](sensor_msgs::msg::PointCloud2 & dst) {
    ++fill_calls;
    // 预设脏数据模拟复用借用缓冲，验证 fill_point_cloud2 会清理/覆写 fields 与 data
    dst.fields.resize(2);
    dst.fields[0].name = "stale";
    dst.data.assign(16, 0xAB);
    fill_point_cloud2(dst, *ref_cloud, expected_stamp, "left_lidar");
  });
  EXPECT_TRUE(published);
  EXPECT_EQ(fill_calls, 1u);

  rclcpp::ExecutorOptions exec_opts;
  exec_opts.context = ctx;
  rclcpp::executors::SingleThreadedExecutor exec(exec_opts);
  exec.add_node(pub_node);
  exec.add_node(sub_node);

  const auto deadline = std::chrono::steady_clock::now() + 1000ms;
  while (std::chrono::steady_clock::now() < deadline) {
    exec.spin_some();
    {
      std::lock_guard lock(mtx);
      if (received_msg) break;
    }
    std::this_thread::sleep_for(5ms);
  }

  {
    std::lock_guard lock(mtx);
    ASSERT_NE(received_msg, nullptr);
    expect_pointcloud2_exact_eq(*received_msg, expected_msg);
  }

  ctx->shutdown("test done");
}

TEST(VanjeeRosWrapperTest, DirectFillLoopbackWrapperMatchesReferenceAndGatesZeroSubscribers)
{
  const auto packet = vanjee_test::make_closing_real_750e_msop_packet();
  const auto [ref_cloud, ref_stamp_s] = decode_real_750e_reference(packet);
  ASSERT_NE(ref_cloud, nullptr);

  auto expected_msg = nebula::ros::to_ros_msg(*ref_cloud);
  expected_msg.header.stamp = rclcpp::Time(static_cast<int64_t>(ref_stamp_s * 1e9));
  expected_msg.header.frame_id = "left_lidar";

  auto ctx = std::make_shared<rclcpp::Context>();
  ctx->init(0, nullptr);

  constexpr uint16_t k_port = 23206;
  auto wrapper = std::make_shared<VanjeeRosWrapper>(
    make_750e_test_options(ctx, "vanjee_direct_fill_loopback", true, k_port));

  // 零订阅期注入第一包：订阅门控应拦截分配与发布
  ASSERT_EQ(wrapper->count_subscribers("vanjee_points"), 0u);
  ASSERT_TRUE(send_udp_packet(k_port, packet));
  std::this_thread::sleep_for(30ms);

  rclcpp::NodeOptions sub_opts;
  sub_opts.context(ctx);
  auto observer = std::make_shared<rclcpp::Node>("direct_fill_observer", sub_opts);

  std::mutex mtx;
  std::vector<sensor_msgs::msg::PointCloud2::SharedPtr> received_clouds;
  auto sub = observer->create_subscription<sensor_msgs::msg::PointCloud2>(
    "vanjee_points", rclcpp::SensorDataQoS(),
    [&](sensor_msgs::msg::PointCloud2::SharedPtr msg) {
      std::lock_guard lock(mtx);
      received_clouds.push_back(std::move(msg));
    });

  rclcpp::ExecutorOptions exec_opts;
  exec_opts.context = ctx;
  rclcpp::executors::SingleThreadedExecutor exec(exec_opts);
  exec.add_node(wrapper);
  exec.add_node(observer);

  const auto discover_deadline = std::chrono::steady_clock::now() + 1000ms;
  while (std::chrono::steady_clock::now() < discover_deadline &&
         wrapper->count_subscribers("vanjee_points") == 0) {
    exec.spin_some();
    std::this_thread::sleep_for(5ms);
  }
  ASSERT_GE(wrapper->count_subscribers("vanjee_points"), 1u);

  // 订阅就绪后注入第二包：直接填充路径应完整发布并与 to_ros_msg 逐字节一致
  ASSERT_TRUE(send_udp_packet(k_port, packet));

  const auto wait_deadline = std::chrono::steady_clock::now() + 1000ms;
  while (std::chrono::steady_clock::now() < wait_deadline) {
    exec.spin_some();
    {
      std::lock_guard lock(mtx);
      if (!received_clouds.empty()) break;
    }
    std::this_thread::sleep_for(5ms);
  }

  {
    std::lock_guard lock(mtx);
    ASSERT_EQ(received_clouds.size(), 1u);
    expect_pointcloud2_exact_eq(*received_clouds.front(), expected_msg);
  }

  ctx->shutdown("test done");
}

TEST(VanjeeRosWrapperTest, SharedWrapperUtilsValidatePollingAndGateAndSubscribers)
{
  // 1) validate_polling_interval_ms 边界校验
  EXPECT_FALSE(validate_polling_interval_ms(0).has_value());
  EXPECT_FALSE(validate_polling_interval_ms(-10).has_value());
  EXPECT_FALSE(
    validate_polling_interval_ms(static_cast<int64_t>(std::numeric_limits<int32_t>::max()) + 1)
      .has_value());
  const auto valid_1 = validate_polling_interval_ms(1);
  ASSERT_TRUE(valid_1.has_value());
  EXPECT_EQ(valid_1.value(), 1);
  const auto valid_max = validate_polling_interval_ms(std::numeric_limits<int32_t>::max());
  ASSERT_TRUE(valid_max.has_value());
  EXPECT_EQ(valid_max.value(), std::numeric_limits<int32_t>::max());

  // 2) has_ros_subscribers 空指针/零订阅/进程内订阅
  auto ctx = std::make_shared<rclcpp::Context>();
  ctx->init(0, nullptr);

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr null_pub;
  EXPECT_FALSE(has_ros_subscribers(null_pub));

  rclcpp::NodeOptions opts;
  opts.context(ctx).use_intra_process_comms(true);
  auto pub_node = std::make_shared<rclcpp::Node>("utils_pub_node", opts);
  auto pub = pub_node->create_publisher<sensor_msgs::msg::PointCloud2>(
    "utils_gate_topic", rclcpp::SensorDataQoS());
  EXPECT_FALSE(has_ros_subscribers(pub));

  auto sub_node = std::make_shared<rclcpp::Node>("utils_sub_node", opts);
  auto sub = sub_node->create_subscription<sensor_msgs::msg::PointCloud2>(
    "utils_gate_topic", rclcpp::SensorDataQoS(),
    [](sensor_msgs::msg::PointCloud2::UniquePtr) {});
  EXPECT_TRUE(has_ros_subscribers(pub));
  (void)sub;

  // 3) check_vanjee_stamp_scale_gate：use_sensor_time=false 不告警；true 且 |delta|>5s 时触发并节流
  std::mutex mtx;
  std::vector<rcl_interfaces::msg::Log> logs;
  auto log_sub = sub_node->create_subscription<rcl_interfaces::msg::Log>(
    "/rosout", 100, [&](rcl_interfaces::msg::Log::SharedPtr msg) {
      std::lock_guard lock(mtx);
      logs.push_back(*msg);
    });
  (void)log_sub;

  rclcpp::ExecutorOptions exec_opts;
  exec_opts.context = ctx;
  rclcpp::executors::SingleThreadedExecutor exec(exec_opts);
  exec.add_node(pub_node);
  exec.add_node(sub_node);

  int64_t last_log_ns = 0;
  // 关闭 use_sensor_time 时即使偏差 37s 也不告警
  check_vanjee_stamp_scale_gate(
    false, 1'000'000'000ULL, 38'000'000'000ULL, true, 0.0, "test_lidar",
    pub_node->get_logger(), *pub_node->get_clock(), last_log_ns);
  EXPECT_EQ(last_log_ns, 0);

  // 开启 use_sensor_time 且偏差 <= 5s 不告警
  check_vanjee_stamp_scale_gate(
    true, 10'000'000'000ULL, 14'000'000'000ULL, true, 0.0, "test_lidar",
    pub_node->get_logger(), *pub_node->get_clock(), last_log_ns);
  EXPECT_EQ(last_log_ns, 0);

  // 开启 use_sensor_time 且偏差 > 5s 触发 ERROR 并记录节流时间戳
  check_vanjee_stamp_scale_gate(
    true, 10'000'000'000ULL, 47'000'000'000ULL, true, 0.0, "test_lidar",
    pub_node->get_logger(), *pub_node->get_clock(), last_log_ns);
  EXPECT_NE(last_log_ns, 0);

  for (int i = 0; i < 10; ++i) {
    exec.spin_some();
    std::this_thread::sleep_for(2ms);
  }
  {
    std::lock_guard lock(mtx);
    bool saw_gate = false;
    for (const auto & l : logs) {
      if (l.level == rcl_interfaces::msg::Log::ERROR &&
          l.msg.find("Vanjee time scale gate") != std::string::npos) {
        saw_gate = true;
      }
    }
    EXPECT_TRUE(saw_gate);
  }

  ctx->shutdown("test done");
}

}  // namespace
