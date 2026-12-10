// Copyright 2025 TIER IV, Inc.

#include "common/test_udp/utils.hpp"
#include "nebula_core_common/util/expected.hpp"
#include "nebula_core_hw_interfaces/connections/udp.hpp"

#include <gtest/gtest.h>
#include <gtest/internal/gtest-internal.h>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <functional>
#include <future>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace nebula::drivers::connections
{

using std::chrono_literals::operator""ms;

static const char * const g_localhost_ip = "127.0.0.1";
static const char * const g_broadcast_ip = "255.255.255.255";
static const char * const g_any_ip = "0.0.0.0";
static const char * const g_multicast_group = "230.1.2.3";
static const char * const g_multicast_group2 = "230.4.5.6";

static const char * const g_sender_ip = "192.168.201.100";
static const uint16_t g_sender_port = 7373;
static const uint16_t g_host_port = 6262;

static const std::chrono::duration g_send_receive_timeout = 100ms;

UdpSocket::callback_t empty_cb()
{
  return [](const auto &, const auto &) {};
}

util::expected<uint64_t, std::string> read_sys_param(const std::string & param_fqn)
{
  std::string path = "/proc/sys/" + param_fqn;
  std::replace(path.begin(), path.end(), '.', '/');
  std::ifstream ifs{path};
  if (!ifs) return "could not read " + param_fqn;

  size_t param{};
  if (!(ifs >> param)) return param_fqn + " has unrecognized format";
  return param;
}

TEST(TestUdp, TestBasicLifecycle)
{
  ASSERT_NO_THROW(
    UdpSocket::Builder(g_localhost_ip, g_host_port).bind().subscribe(empty_cb()).unsubscribe());
}

TEST(TestUdp, TestSpecialAddressesBind)
{
  ASSERT_THROW(UdpSocket::Builder(g_broadcast_ip, g_host_port), UsageError);
  ASSERT_NO_THROW(UdpSocket::Builder(g_any_ip, g_host_port).bind());
}

TEST(TestUdp, TestBuilderInvalidIp)
{
  ASSERT_THROW(UdpSocket::Builder("invalid_ip", g_host_port), UsageError);
  ASSERT_THROW(UdpSocket::Builder("999.999.999.999", g_host_port), UsageError);
}

TEST(TestUdp, TestJoiningInvalidMulticastGroup)
{
  ASSERT_THROW(
    UdpSocket::Builder(g_localhost_ip, g_host_port).join_multicast_group(g_broadcast_ip).bind(),
    SocketError);
}

TEST(TestUdp, TestBufferResize)
{
  auto rmem_max_maybe = read_sys_param("net.core.rmem_max");
  if (!rmem_max_maybe.has_value()) GTEST_SKIP() << rmem_max_maybe.error();
  size_t rmem_max = rmem_max_maybe.value();

  // Setting buffer sizes up to and including rmem_max shall succeed
  ASSERT_NO_THROW(
    UdpSocket::Builder(g_localhost_ip, g_host_port).set_socket_buffer_size(rmem_max).bind());

  // Linux only supports sizes up to INT32_MAX
  ASSERT_THROW(
    UdpSocket::Builder(g_localhost_ip, g_host_port)
      .set_socket_buffer_size(static_cast<size_t>(INT32_MAX) + 1)
      .bind(),
    UsageError);
}

TEST(TestUdp, TestCorrectUsageIsEnforced)
{
  // The following functions can be called in any order, any number of times
  ASSERT_NO_THROW(
    UdpSocket::Builder(g_localhost_ip, g_host_port)
      .set_polling_interval(20)
      .set_socket_buffer_size(3000)
      .set_mtu(1600)
      .limit_to_sender(g_sender_ip, g_sender_port)
      .set_polling_interval(20)
      .set_socket_buffer_size(3000)
      .set_mtu(1600)
      .set_send_destination(g_sender_ip, g_sender_port)
      .limit_to_sender(g_sender_ip, g_sender_port)
      .bind());

  // Only one multicast group can be joined
  ASSERT_THROW(
    UdpSocket::Builder(g_localhost_ip, g_host_port)
      .join_multicast_group(g_multicast_group)
      .join_multicast_group(g_multicast_group2),
    UsageError);

  // Pre-existing subscriptions shall be gracefully unsubscribed when a new subscription is created
  ASSERT_NO_THROW(
    UdpSocket::Builder(g_localhost_ip, g_host_port)
      .bind()
      .subscribe(empty_cb())
      .subscribe(empty_cb()));

  // Explicitly unsubscribing shall be supported
  ASSERT_NO_THROW(
    UdpSocket::Builder(g_localhost_ip, g_host_port)
      .bind()
      .subscribe(empty_cb())
      .unsubscribe()
      .subscribe(empty_cb()));

  // Unsubscribing on a non-subscribed socket shall also be supported
  ASSERT_NO_THROW(UdpSocket::Builder(g_localhost_ip, g_host_port).bind().unsubscribe());

  // Null thread factories shall be rejected
  ASSERT_THROW(
    UdpSocket::Builder(g_localhost_ip, g_host_port).bind().subscribe(empty_cb(), nullptr),
    UsageError);
}

TEST(TestUdp, TestReceiving)
{
  const std::vector<uint8_t> payload{1, 2, 3};
  auto sock = UdpSocket::Builder(g_localhost_ip, g_host_port).bind();

  auto err_no_opt = udp_send(g_localhost_ip, g_host_port, payload);
  if (err_no_opt.has_value()) GTEST_SKIP() << strerror(err_no_opt.value());

  auto result_opt = receive_once(sock, g_send_receive_timeout);

  ASSERT_TRUE(result_opt.has_value());
  auto const & [recv_payload, metadata] = result_opt.value();
  ASSERT_EQ(recv_payload, payload);
  ASSERT_FALSE(metadata.truncated);
  ASSERT_EQ(metadata.n_packets_dropped_since_last_receive, 0);

  // TODO(mojomex): currently cannot test timestamping on loopback interface (no timestamp produced)
}

TEST(TestUdp, TestReceivingOversized)
{
  const size_t mtu = 1500;
  std::vector<uint8_t> payload;
  payload.resize(mtu + 1, 0x42);
  auto sock = UdpSocket::Builder(g_localhost_ip, g_host_port).set_mtu(mtu).bind();

  auto err_no_opt = udp_send(g_localhost_ip, g_host_port, payload);
  if (err_no_opt.has_value()) GTEST_SKIP() << strerror(err_no_opt.value());

  auto result_opt = receive_once(sock, g_send_receive_timeout);

  ASSERT_TRUE(result_opt.has_value());
  auto const & [recv_payload, metadata] = result_opt.value();
  ASSERT_EQ(recv_payload.size(), mtu);
  ASSERT_TRUE(std::equal(recv_payload.begin(), recv_payload.end(), payload.begin()));
  ASSERT_TRUE(metadata.truncated);
  ASSERT_EQ(metadata.n_packets_dropped_since_last_receive, 0);
}

TEST(TestUdp, TestFilteringSender)
{
  std::vector<uint8_t> payload{1, 2, 3};
  auto sock = UdpSocket::Builder(g_localhost_ip, g_host_port)
                .limit_to_sender(g_sender_ip, g_sender_port)
                .bind();

  auto err_no_opt = udp_send(g_localhost_ip, g_host_port, payload);
  if (err_no_opt.has_value()) GTEST_SKIP() << strerror(err_no_opt.value());

  auto result_opt = receive_once(sock, g_send_receive_timeout);
  ASSERT_FALSE(result_opt.has_value());
}

TEST(TestUdp, TestMoveable)
{
  std::vector<uint8_t> payload{1, 2, 3};

  size_t n_received = 0;

  auto sock = UdpSocket::Builder(g_localhost_ip, g_host_port).bind();
  sock.subscribe([&n_received](const auto &, const auto &) { n_received++; });

  auto err_no_opt = udp_send(g_localhost_ip, g_host_port, payload);
  if (err_no_opt.has_value()) GTEST_SKIP() << strerror(err_no_opt.value());

  // The subscription moves to the new socket object
  UdpSocket sock2{std::move(sock)};
  ASSERT_TRUE(sock2.is_subscribed());

  err_no_opt = udp_send(g_localhost_ip, g_host_port, payload);
  if (err_no_opt.has_value()) GTEST_SKIP() << strerror(err_no_opt.value());

  std::this_thread::sleep_for(100ms);
  ASSERT_EQ(n_received, 2);
}

TEST(TestUdp, TestThreadFactoryCreatesReceiverThread)
{
  const std::vector<uint8_t> payload{1, 2, 3};

  std::promise<void> received_promise;
  auto received_future = received_promise.get_future();
  size_t n_factory_calls = 0;

  auto sock = UdpSocket::Builder(g_localhost_ip, g_host_port).bind();
  sock.subscribe(
    [&received_promise](const auto &, const auto &) { received_promise.set_value(); },
    [&n_factory_calls](std::function<void()> && thread_body) {
      n_factory_calls++;
      return std::thread(std::move(thread_body));
    });

  ASSERT_EQ(n_factory_calls, 1);

  auto err_no_opt = udp_send(g_localhost_ip, g_host_port, payload);
  if (err_no_opt.has_value()) GTEST_SKIP() << strerror(err_no_opt.value());

  ASSERT_EQ(received_future.wait_for(g_send_receive_timeout), std::future_status::ready);

  // Unsubscribing joins the factory-created thread without further factory calls
  sock.unsubscribe();
  ASSERT_EQ(n_factory_calls, 1);
}

TEST(TestUdp, TestThreadFactoryPersistsAcrossResubscribe)
{
  size_t n_factory_calls = 0;
  UdpSocket::thread_factory_t factory = [&n_factory_calls](std::function<void()> && thread_body) {
    n_factory_calls++;
    return std::thread(std::move(thread_body));
  };

  auto sock = UdpSocket::Builder(g_localhost_ip, g_host_port).bind();
  sock.subscribe(empty_cb(), factory);
  ASSERT_EQ(n_factory_calls, 1);

  // Unsubscribing keeps the socket usable; re-subscribing launches through the factory again
  sock.unsubscribe();
  sock.subscribe(empty_cb(), factory);
  ASSERT_EQ(n_factory_calls, 2);

  // The socket stores the factory as a member: moving a subscribed socket relaunches the
  // receiver thread through the stored factory, without the caller re-passing it
  UdpSocket sock2{std::move(sock)};
  ASSERT_TRUE(sock2.is_subscribed());
  ASSERT_EQ(n_factory_calls, 3);
}

TEST(TestUdp, TestSending)
{
  const std::vector<uint8_t> payload{1, 2, 3};

  // A socket without a send destination shall not be able to send
  auto sock = UdpSocket::Builder(g_localhost_ip, g_host_port).bind();
  ASSERT_THROW(sock.send(payload), UsageError);

  // A socket with a send destination shall be able to send
  auto sock2 = UdpSocket::Builder(g_localhost_ip, g_host_port)
                 .set_send_destination(g_localhost_ip, g_host_port)
                 .bind();
  ASSERT_NO_THROW(sock2.send(payload));

  // The sent payload shall be received by the destination
  auto result3 = receive_once(sock2, g_send_receive_timeout);
  ASSERT_TRUE(result3.has_value());
  auto const & [recv_payload, metadata] = result3.value();
  ASSERT_EQ(recv_payload, payload);
}

TEST(TestUdp, TestSetPollingInterval)
{
  ASSERT_NO_THROW(UdpSocket::Builder(g_localhost_ip, g_host_port).set_polling_interval(50).bind());
}

TEST(TestUdp, TestPollingIntervalTakesEffect)
{
  const std::vector<uint8_t> payload{1, 2, 3};

  auto measure_idle_wakeups = [&](int32_t polling_ms) -> std::optional<uint64_t> {
    std::promise<UdpSocket::RxMetadata> promise;
    auto future = promise.get_future();
    bool done = false;

    auto sock =
      UdpSocket::Builder(g_localhost_ip, g_host_port).set_polling_interval(polling_ms).bind();
    sock.subscribe([&](const auto &, const auto & metadata) {
      if (done) return;
      done = true;
      promise.set_value(metadata);
    });

    std::this_thread::sleep_for(160ms);
    auto err_no_opt = udp_send(g_localhost_ip, g_host_port, payload);
    if (err_no_opt.has_value()) {
      sock.unsubscribe();
      return std::nullopt;
    }

    auto status = future.wait_for(g_send_receive_timeout);
    sock.unsubscribe();
    if (status != std::future_status::ready) return std::nullopt;
    return future.get().packet_perf_counters.n_woken_without_data;
  };

  auto wakeups_10ms = measure_idle_wakeups(10);
  if (!wakeups_10ms.has_value()) GTEST_SKIP() << "Loopback UDP send/recv unavailable";
  auto wakeups_50ms = measure_idle_wakeups(50);
  ASSERT_TRUE(wakeups_50ms.has_value());

  EXPECT_GE(*wakeups_10ms, 6u);
  EXPECT_GE(*wakeups_50ms, 1u);
  EXPECT_LE(*wakeups_50ms, 4u);
  EXPECT_LT(*wakeups_50ms, *wakeups_10ms);
}

TEST(TestUdp, TestUnsubscribeBoundedOnIdleSocket)
{
  auto sock = UdpSocket::Builder(g_localhost_ip, g_host_port).set_polling_interval(50).bind();
  sock.subscribe(empty_cb());
  ASSERT_TRUE(sock.is_subscribed());

  // 确保接收线程已进入 poll(..., 50) 空等待
  std::this_thread::sleep_for(10ms);

  const auto t0 = std::chrono::steady_clock::now();
  sock.unsubscribe();
  const auto elapsed = std::chrono::steady_clock::now() - t0;

  EXPECT_FALSE(sock.is_subscribed());
  EXPECT_LT(elapsed, 120ms);
}

TEST(TestUdp, TestDisablePerfCountersSkipsTiming)
{
  const std::vector<uint8_t> payload{1, 2, 3};

  auto sock_disabled =
    UdpSocket::Builder(g_localhost_ip, g_host_port).enable_perf_counters(false).bind();
  auto err_no_opt = udp_send(g_localhost_ip, g_host_port, payload);
  if (err_no_opt.has_value()) GTEST_SKIP() << strerror(err_no_opt.value());

  auto res_disabled = receive_once(sock_disabled, g_send_receive_timeout);
  ASSERT_TRUE(res_disabled.has_value());
  EXPECT_EQ(res_disabled->second.packet_perf_counters.receive_duration_ns, 0u);

  auto sock_enabled =
    UdpSocket::Builder(g_localhost_ip, g_host_port).enable_perf_counters(true).bind();
  err_no_opt = udp_send(g_localhost_ip, g_host_port, payload);
  if (err_no_opt.has_value()) GTEST_SKIP() << strerror(err_no_opt.value());

  auto res_enabled = receive_once(sock_enabled, g_send_receive_timeout);
  ASSERT_TRUE(res_enabled.has_value());
  EXPECT_GT(res_enabled->second.packet_perf_counters.receive_duration_ns, 0u);
}

TEST(TestUdp, TestParallelRequestUnsubscribe)
{
  std::vector<UdpSocket> sockets;
  sockets.reserve(4);
  for (uint16_t i = 0; i < 4; ++i) {
    sockets.emplace_back(
      UdpSocket::Builder(g_localhost_ip, static_cast<uint16_t>(g_host_port + i))
        .set_polling_interval(50)
        .bind());
    sockets.back().subscribe(empty_cb());
  }

  std::this_thread::sleep_for(10ms);

  const auto t0 = std::chrono::steady_clock::now();
  for (auto & sock : sockets) {
    sock.request_unsubscribe();
  }
  for (auto & sock : sockets) {
    sock.unsubscribe();
  }
  const auto elapsed = std::chrono::steady_clock::now() - t0;

  for (auto & sock : sockets) {
    EXPECT_FALSE(sock.is_subscribed());
  }
  EXPECT_LT(elapsed, 120ms);
}

}  // namespace nebula::drivers::connections

int main(int argc, char * argv[])
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
