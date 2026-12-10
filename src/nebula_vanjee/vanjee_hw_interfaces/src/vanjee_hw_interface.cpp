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

#include "vanjee_hw_interfaces/vanjee_hw_interface.hpp"

#include <chrono>

namespace nebula::drivers
{

namespace
{
/// MTU-sized receive buffer: the largest Vanjee packet is 1384 B.
constexpr size_t k_mtu_size = 1500;
/// Vendor DIFOP sender interval (difop_base.hpp getSendInterval).
constexpr auto k_difop_send_interval = std::chrono::milliseconds(1000);
}  // namespace

const char * VanjeeHwInterface::to_cstr(Error::Code code)
{
  switch (code) {
    case Error::Code::CALLBACK_NOT_REGISTERED:
      return "scan callback not registered";
    case Error::Code::INVALID_CALLBACK:
      return "invalid scan callback";
    case Error::Code::SOCKET_OPEN_FAILED:
      return "UDP socket creation/bind failed";
    case Error::Code::SOCKET_CLOSE_FAILED:
      return "UDP socket teardown failed";
    case Error::Code::INVALID_OPERATION:
      return "operation invalid in the current state";
    default:
      return "unknown hardware interface error";
  }
}

VanjeeHwInterface::VanjeeHwInterface(std::shared_ptr<const VanjeeSensorConfiguration> config)
: config_(std::move(config))
{
}

VanjeeHwInterface::~VanjeeHwInterface()
{
  sensor_interface_stop();
}

util::expected<std::monostate, VanjeeHwInterface::Error>
VanjeeHwInterface::sensor_interface_start()
{
  if (!packet_callback_) {
    return Error{Error::Code::CALLBACK_NOT_REGISTERED, "call register_scan_callback first"};
  }

  auto builder =
    connections::UdpSocket::Builder(config_->host_ip, config_->data_port);
  if (!config_->multicast_ip.empty() && config_->multicast_ip != "0.0.0.0") {
    builder.join_multicast_group(config_->multicast_ip);
  }
  builder.set_mtu(k_mtu_size);
  builder.set_polling_interval(config_->polling_interval_ms);
  builder.enable_perf_counters(config_->enable_debug_timing);
  try {
    builder.set_socket_buffer_size(config_->udp_socket_receive_buffer_size_bytes);
  } catch (const connections::SocketError & e) {
    return Error{
      Error::Code::SOCKET_OPEN_FAILED,
      "could not set socket receive buffer size to " +
        std::to_string(config_->udp_socket_receive_buffer_size_bytes) +
        " (try increasing net.core.rmem_max): " + e.what()};
  }

  if (config_->send_difop) {
    builder.set_send_destination(config_->sensor_ip, config_->sensor_difop_port);
  }

  try {
    udp_socket_.emplace(std::move(builder).bind());
  } catch (const connections::SocketError & e) {
    return Error{Error::Code::SOCKET_OPEN_FAILED, e.what()};
  }

  udp_socket_->subscribe(
    [this](std::vector<uint8_t> & packet, const connections::UdpSocket::RxMetadata & metadata) {
      std::lock_guard lock(callback_mutex_);
      if (packet_callback_ && *packet_callback_) {
        (*packet_callback_)(packet, metadata);
      }
    });

  if (config_->send_difop) {
    difop_frame_ = build_protocol_version_frame();
    difop_sender_running_ = true;
    difop_sender_thread_ = std::thread([this] { difop_sender_loop(); });
  }

  return std::monostate{};
}

void VanjeeHwInterface::request_stop() noexcept
{
  difop_sender_running_ = false;
  if (udp_socket_) {
    udp_socket_->request_unsubscribe();
  }
}

void VanjeeHwInterface::stop_all(const std::vector<VanjeeHwInterface *> & interfaces)
{
  for (auto * iface : interfaces) {
    if (iface) {
      iface->request_stop();
    }
  }
  for (auto * iface : interfaces) {
    if (iface) {
      iface->sensor_interface_stop();
    }
  }
}

util::expected<std::monostate, VanjeeHwInterface::Error>
VanjeeHwInterface::sensor_interface_stop()
{
  request_stop();
  if (difop_sender_thread_.joinable()) {
    difop_sender_thread_.join();
  }

  if (udp_socket_) {
    udp_socket_->unsubscribe();
    udp_socket_.reset();
  }
  return std::monostate{};
}

util::expected<std::monostate, VanjeeHwInterface::Error>
VanjeeHwInterface::register_scan_callback(connections::UdpSocket::callback_t scan_callback)
{
  if (!scan_callback) {
    return Error{Error::Code::INVALID_CALLBACK, "empty scan callback"};
  }
  std::lock_guard lock(callback_mutex_);
  packet_callback_ = std::make_shared<connections::UdpSocket::callback_t>(std::move(scan_callback));
  return std::monostate{};
}

std::vector<uint8_t> VanjeeHwInterface::build_protocol_version_frame() const
{
  // DeviceType: 750 = {0x01, 0x01}, 760 = {0x02, 0x01}
  // (protocol_abstract_750.hpp:53 / protocol_abstract_760.hpp:53).
  const bool is_760 = config_->sensor_model == SensorModel::VANJEE_760;
  const uint8_t device_type_high = is_760 ? 0x02 : 0x01;
  const uint8_t device_type_low = 0x01;

  // Frame: FF AA | Length(BE) | Idx(2) | Timestamp(4) | CheckType | Type |
  //        DeviceType(2) | Remain(8) | MainCmd | SubCmd | CmdParams(2) |
  //        Content(2) | Check(2) | EE EE
  // Length = everything from Length through Check = 28 → total frame 32.
  std::vector<uint8_t> frame;
  frame.reserve(32);
  frame.push_back(0xFF);
  frame.push_back(0xAA);
  frame.push_back(0x00);
  frame.push_back(0x1C);  // Length = 28 (big-endian)
  frame.push_back(0x00);
  frame.push_back(0x00);          // Idx
  frame.insert(frame.end(), {0x00, 0x00, 0x00, 0x00});  // Timestamp
  frame.push_back(0x01);          // CheckType = XOR
  frame.push_back(0x01);          // Type
  frame.push_back(device_type_high);
  frame.push_back(device_type_low);
  frame.insert(frame.end(), 8, 0x00);  // Remain
  frame.push_back(0xFF);               // MainCmd: set protocol version
  frame.push_back(0x00);               // SubCmd
  frame.insert(frame.end(), {0x00, 0x00});  // CmdParams
  frame.insert(frame.end(), {0x01, 0x00});  // Content: protocol 0x0100

  // Check = {0, xor(Length..Content)} (GetBytesVersionBase)
  uint8_t xor_check = 0x00;
  for (size_t i = 2; i < frame.size(); ++i) {
    xor_check ^= frame[i];
  }
  frame.push_back(0x00);
  frame.push_back(xor_check);
  frame.push_back(0xEE);
  frame.push_back(0xEE);
  return frame;
}

void VanjeeHwInterface::difop_sender_loop()
{
  while (difop_sender_running_) {
    if (udp_socket_) {
      try {
        udp_socket_->send(difop_frame_);
      } catch (const connections::SocketError &) {
        // transient; retry on the next tick
      }
    }
    // 1 s interval in 10 ms slices so stop() reacts quickly
    for (int i = 0; i < 100 && difop_sender_running_; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }
}

}  // namespace nebula::drivers
