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

#ifndef VANJEE_DECODERS__VANJEE_SCAN_DECODER_HPP_
#define VANJEE_DECODERS__VANJEE_SCAN_DECODER_HPP_

#include <nebula_core_common/point_types.hpp>
#include <nebula_core_common/util/expected.hpp>

#include <cstdint>
#include <functional>
#include <vector>

namespace nebula::drivers
{

/// @brief Errors that can occur while decoding a Vanjee packet
enum class VanjeeDecodeError : uint8_t
{
  NOT_MSOP,         ///< Datagram is not a supported Vanjee MSOP packet
  PACKET_PARSE_FAILED,  ///< Magic/size/tail/checksum validation failed
  CALIBRATION_MISSING,  ///< 750 decode without HA/VA calibration tables
  OUT_OF_RANGE,     ///< Data block outside of the packet buffer
};

/// @brief Metadata for a decoded packet
struct VanjeePacketMetadata
{
  /// Timestamp embedded in the packet header (ns). 0 when absent.
  uint64_t packet_timestamp_ns{};
  /// Whether a scan completed with this packet
  bool did_scan_complete{false};
  /// TimestampInfo clock_source byte (packet[39]); 3 = PTP(见
  /// VANJEE_CLOCK_SOURCE_PTP)。票 07 B4:由 wrapper 消费做失锁节流告警,
  /// 失锁不得无声。
  uint8_t clock_source{};
  /// select_timestamp() 的返回值(本 scan 的基准时戳;use_sensor_time=true 时
  /// 已含 timestamp_offset_sec 换算,false 时为主机收包戳)。票 07 票外加固:
  /// wrapper 时间尺度合理性门消费——换算仍单点在 decoder,wrapper 不重复换算。
  uint64_t selected_scan_timestamp_ns{};
};

/// @brief Result of one unpack() call
struct VanjeePacketDecodeResult
{
  /// Pure decode time of this packet (ns)
  uint64_t decode_time_ns{0};
  /// Callback (publish) time accumulated during this unpack() call (ns)
  uint64_t callback_time_ns{0};
  /// Metadata on success, error on failure. Note: util::expected has no
  /// default constructor — always initialize this member (aggregate init).
  util::expected<VanjeePacketMetadata, VanjeeDecodeError> metadata_or_error;
};

/// @brief Interface shared by the Vanjee 750 and 760 decoders.
/// Follows the push-model of HesaiScanDecoder: packets go in through
/// unpack(), finished scans are delivered through the registered callback.
class VanjeeScanDecoder
{
public:
  using pointcloud_callback_t =
    std::function<void(const NebulaPointCloudPtr & pointcloud, double timestamp_s)>;

  VanjeeScanDecoder(VanjeeScanDecoder && c) = delete;
  VanjeeScanDecoder & operator=(VanjeeScanDecoder && c) = delete;
  VanjeeScanDecoder(const VanjeeScanDecoder & c) = delete;
  VanjeeScanDecoder & operator=(const VanjeeScanDecoder & c) = delete;

  virtual ~VanjeeScanDecoder() = default;
  VanjeeScanDecoder() = default;

  /// @brief Decode one raw datagram and append its points to the current scan.
  /// @param packet Raw UDP payload
  /// @param receive_time_ns Host receive time of the datagram (kernel
  ///        SO_TIMESTAMP when available); used when use_sensor_time is false.
  virtual VanjeePacketDecodeResult unpack(
    const std::vector<uint8_t> & packet, uint64_t receive_time_ns) = 0;

  virtual void set_pointcloud_callback(pointcloud_callback_t callback) = 0;
};

}  // namespace nebula::drivers

#endif  // VANJEE_DECODERS__VANJEE_SCAN_DECODER_HPP_
