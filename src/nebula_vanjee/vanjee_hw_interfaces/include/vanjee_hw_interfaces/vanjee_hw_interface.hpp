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
// Hardware interface for the Vanjee 750 / 760: one UDP socket per sensor
// (the vendor SDK also receives MSOP and DIFOP on the same port, both are
// recognized by preamble, see docs/vanjee/VENDOR_DRIVER_ANALYSIS.md).

#ifndef VANJEE_HW_INTERFACES__VANJEE_HW_INTERFACE_HPP_
#define VANJEE_HW_INTERFACES__VANJEE_HW_INTERFACE_HPP_

#include <nebula_core_common/util/expected.hpp>
#include <nebula_core_hw_interfaces/connections/udp.hpp>
#include <vanjee_common/vanjee_common.hpp>

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace nebula::drivers
{

/// @brief Receives raw Vanjee packets and forwards them to a registered callback.
class VanjeeHwInterface
{
public:
  struct Error
  {
    enum class Code : uint8_t {
      CALLBACK_NOT_REGISTERED,
      INVALID_CALLBACK,
      SOCKET_OPEN_FAILED,
      SOCKET_CLOSE_FAILED,
      INVALID_OPERATION,
    };

    Code code;
    std::string message;
  };

  static const char * to_cstr(Error::Code code);

  explicit VanjeeHwInterface(std::shared_ptr<const VanjeeSensorConfiguration> config);
  ~VanjeeHwInterface();

  /// @brief Start packet reception (bind + subscribe).
  util::expected<std::monostate, Error> sensor_interface_start();

  /// @brief 仅置位停止标志而不阻塞等待线程退出，供多路并行停机前先广播停止意图
  void request_stop() noexcept;

  /// @brief 并行停止多个硬件接口实例：先统一置位停止状态再统一等待线程退出
  static void stop_all(const std::vector<VanjeeHwInterface *> & interfaces);

  /// @brief Stop packet reception and the optional DIFOP sender thread.
  util::expected<std::monostate, Error> sensor_interface_stop();

  /// @brief Register or replace the callback invoked for each incoming packet.
  util::expected<std::monostate, Error> register_scan_callback(
    connections::UdpSocket::callback_t scan_callback);

private:
  /// @brief Build the vendor "set protocol version" DIFOP frame
  /// (MainCmd 0xFF / SubCmd 0x00, content {0x01, 0x00}), byte-exact per
  /// vendor ProtocolBase::GetBytesVersionBase
  /// (driver/*/.../difop/protocol_base.hpp:403-439) with CheckType=XOR.
  std::vector<uint8_t> build_protocol_version_frame() const;

  void difop_sender_loop();

  std::shared_ptr<const VanjeeSensorConfiguration> config_;
  std::optional<connections::UdpSocket> udp_socket_;
  std::shared_ptr<connections::UdpSocket::callback_t> packet_callback_;
  std::mutex callback_mutex_;

  std::thread difop_sender_thread_;
  std::atomic<bool> difop_sender_running_{false};
  std::vector<uint8_t> difop_frame_;
};

}  // namespace nebula::drivers

#endif  // VANJEE_HW_INTERFACES__VANJEE_HW_INTERFACE_HPP_
