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
// 硬件接口与解码器调试计时门控、多实例并行停机单测。

#include "packet_builder.hpp"
#include "real_msop_fixture.hpp"

#include <vanjee_common/vanjee_common.hpp>
#include <vanjee_decoders/vanjee_driver.hpp>
#include <vanjee_hw_interfaces/vanjee_hw_interface.hpp>

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstring>
#include <future>
#include <memory>
#include <thread>
#include <vector>

namespace
{

using namespace nebula::drivers;
using std::chrono_literals::operator""ms;

bool send_udp_localhost(uint16_t port, const std::vector<uint8_t> & payload)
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

TEST(VanjeeHwInterfaceTest, DefaultConfigAlignsPollingAndBuffer)
{
  VanjeeSensorConfiguration cfg{};
  EXPECT_EQ(cfg.polling_interval_ms, 50);
  EXPECT_EQ(cfg.udp_socket_receive_buffer_size_bytes, 8'000'000u);
  EXPECT_FALSE(cfg.enable_debug_timing);
}

TEST(VanjeeHwInterfaceTest, DebugTimingFlagControlsUdpPerfCounters)
{
  auto run_once = [](bool enable_debug_timing, uint16_t port, uint64_t & out_duration_ns) {
    auto cfg = std::make_shared<VanjeeSensorConfiguration>(
      vanjee_test::make_config(SensorModel::VANJEE_750));
    cfg->host_ip = "127.0.0.1";
    cfg->data_port = port;
    cfg->polling_interval_ms = 20;
    cfg->enable_debug_timing = enable_debug_timing;

    VanjeeHwInterface hw(cfg);
    std::promise<connections::UdpSocket::RxMetadata> promise;
    auto future = promise.get_future();
    bool got = false;
    ASSERT_TRUE(hw.register_scan_callback(
      [&](std::vector<uint8_t> &, const connections::UdpSocket::RxMetadata & meta) {
        if (got) return;
        got = true;
        promise.set_value(meta);
      }).has_value());
    ASSERT_TRUE(hw.sensor_interface_start().has_value());
    const auto pkt = vanjee_test::make_closing_real_750e_msop_packet();
    ASSERT_TRUE(send_udp_localhost(port, pkt));
    ASSERT_EQ(future.wait_for(200ms), std::future_status::ready);
    hw.sensor_interface_stop();
    out_duration_ns = future.get().packet_perf_counters.receive_duration_ns;
  };

  uint64_t duration_off = 1;
  uint64_t duration_on = 0;
  ASSERT_NO_FATAL_FAILURE(run_once(false, 22001, duration_off));
  ASSERT_NO_FATAL_FAILURE(run_once(true, 22002, duration_on));
  EXPECT_EQ(duration_off, 0u);
  EXPECT_GT(duration_on, 0u);
}

TEST(VanjeeHwInterfaceTest, ParallelStopAllConvergesWithinSinglePollingWindow)
{
  constexpr size_t k_num_lidars = 4;
  std::vector<std::unique_ptr<VanjeeHwInterface>> interfaces;
  std::vector<VanjeeHwInterface *> raw_ptrs;
  interfaces.reserve(k_num_lidars);
  raw_ptrs.reserve(k_num_lidars);

  for (size_t i = 0; i < k_num_lidars; ++i) {
    auto cfg = std::make_shared<VanjeeSensorConfiguration>(
      vanjee_test::make_config(SensorModel::VANJEE_760));
    cfg->host_ip = "127.0.0.1";
    cfg->data_port = static_cast<uint16_t>(22101 + i);
    cfg->polling_interval_ms = 50;

    auto hw = std::make_unique<VanjeeHwInterface>(cfg);
    ASSERT_TRUE(
      hw->register_scan_callback([](std::vector<uint8_t> &, const auto &) {}).has_value());
    ASSERT_TRUE(hw->sensor_interface_start().has_value());
    raw_ptrs.push_back(hw.get());
    interfaces.push_back(std::move(hw));
  }

  // 等待四路均进入 50 ms 空轮询窗口
  std::this_thread::sleep_for(10ms);

  const auto t0 = std::chrono::steady_clock::now();
  VanjeeHwInterface::stop_all(raw_ptrs);
  const auto elapsed = std::chrono::steady_clock::now() - t0;

  // 若四路串行停机将达 ~200 ms；并行停机应收敛在单倍轮询周期量级
  EXPECT_LT(elapsed, 120ms);
}

TEST(VanjeeHwInterfaceTest, DecoderDebugTimingGatingPreservesRealMsopOutput)
{
  const auto calibration_or_err = VanjeeCalibrationConfiguration::from_files(
    std::string(VANJEE_DECODERS_SOURCE_DIR) + "/calibration/Vanjee_750E_HA.csv",
    std::string(VANJEE_DECODERS_SOURCE_DIR) + "/calibration/Vanjee_750E_VA.csv");
  ASSERT_TRUE(calibration_or_err.has_value()) << calibration_or_err.error();
  const auto calibration =
    std::make_shared<VanjeeCalibrationConfiguration>(calibration_or_err.value());

  const auto packet = vanjee_test::make_closing_real_750e_msop_packet();

  auto decode_with_flag = [&](bool enable_debug_timing) {
    auto cfg = std::make_shared<VanjeeSensorConfiguration>(
      vanjee_test::make_config(SensorModel::VANJEE_750));
    cfg->enable_debug_timing = enable_debug_timing;

    std::vector<NebulaPoint> captured_points;
    double captured_stamp_s = 0.0;
    VanjeeDriver driver(
      cfg, calibration, [&](const NebulaPointCloudPtr & cloud, double stamp_s) {
        captured_stamp_s = stamp_s;
        captured_points.assign(cloud->begin(), cloud->end());
      });
    const auto res = driver.parse_cloud_packet(packet, 0);
    return std::make_tuple(res, std::move(captured_points), captured_stamp_s);
  };

  const auto [res_off, pts_off, stamp_off] = decode_with_flag(false);
  const auto [res_on, pts_on, stamp_on] = decode_with_flag(true);

  ASSERT_TRUE(res_off.metadata_or_error.has_value());
  ASSERT_TRUE(res_on.metadata_or_error.has_value());
  EXPECT_EQ(res_off.decode_time_ns, 0u);
  EXPECT_EQ(res_off.callback_time_ns, 0u);
  EXPECT_GT(res_on.decode_time_ns, 0u);
  EXPECT_GT(res_on.callback_time_ns, 0u);

  EXPECT_DOUBLE_EQ(stamp_off, stamp_on);
  ASSERT_EQ(pts_off.size(), pts_on.size());
  ASSERT_FALSE(pts_off.empty());
  for (size_t i = 0; i < pts_off.size(); ++i) {
    EXPECT_FLOAT_EQ(pts_off[i].x, pts_on[i].x);
    EXPECT_FLOAT_EQ(pts_off[i].y, pts_on[i].y);
    EXPECT_FLOAT_EQ(pts_off[i].z, pts_on[i].z);
    EXPECT_EQ(pts_off[i].intensity, pts_on[i].intensity);
    EXPECT_EQ(pts_off[i].channel, pts_on[i].channel);
    EXPECT_EQ(pts_off[i].time_stamp, pts_on[i].time_stamp);
  }
}

}  // namespace
