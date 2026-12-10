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
// Vanjee (Wanji) 750 / 760 common types.
// Protocol ground truth: vendor SDKs under driver/vanjee_lidar_750_sdk and
// driver/vanjee_lidar_760_sdk (read-only reference), see
// nebula_ws/docs/vanjee/VENDOR_DRIVER_ANALYSIS.md for the full mapping.

#ifndef VANJEE_COMMON__VANJEE_COMMON_HPP_
#define VANJEE_COMMON__VANJEE_COMMON_HPP_

#include <nebula_core_common/nebula_common.hpp>
#include <nebula_core_common/nebula_status.hpp>
#include <nebula_core_common/util/expected.hpp>

#include <cstdint>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace nebula::drivers
{

/// Raw MSOP preamble bytes of the Vanjee "general protocol" family.
inline constexpr uint8_t VANJEE_MSOP_MAGIC[2] = {0xFF, 0xCC};
/// Legacy 750A distance-mode preamble.
inline constexpr uint8_t VANJEE_MSOP_MAGIC_750A_DISTANCE[2] = {0xFF, 0xDD};
/// DIFOP (command) frame preamble / tail.
inline constexpr uint8_t VANJEE_DIFOP_MAGIC[2] = {0xFF, 0xAA};
inline constexpr uint8_t VANJEE_FRAME_TAIL[2] = {0xEE, 0xEE};

/// Fixed size of the "general protocol" V1.x point cloud packet header.
inline constexpr size_t VANJEE_MSOP_HEADER_SIZE = 66;
/// Maximum number of data units in one 750 data block (fixed-size region).
inline constexpr uint16_t VANJEE_750_MAX_UNITS_PER_BLOCK = 150;
/// Number of channels (lines) of the 760 in one data block.
inline constexpr uint16_t VANJEE_760_CHANNELS_PER_BLOCK = 192;
/// Margin (rows/cols) baked into the 750 CSV angle tables:
/// table[r + 20][c + 20] is the active (r, c) entry.
inline constexpr int VANJEE_750_TABLE_MARGIN = 20;

/// "General protocol" TimestampInfo clock_source byte (packet[39]):
/// 3 = PTP(雷达已锁定 PTP grandmaster)。票 07 B4 失锁告警的判据枚举,
/// 两版 wrapper 共用,与 GLOSSARY 判定口径一致。
inline constexpr uint8_t VANJEE_CLOCK_SOURCE_PTP = 3;

/// 时间尺度合理性门阈值(票 07 票外加固,两版 wrapper 共用):换算后帧时戳与
/// 主机 CLOCK_REALTIME 之差 |Δ| 超过 5s 判时间尺度异常。这是合理性门而不是
/// 补偿:5s 远大于任何正常时延(百毫秒级),只用来拦 37 秒量级的时间尺度
/// 错配(设备侧 UTC 偏移值与驱动 offset 不匹配/未锁定)。
inline constexpr int64_t VANJEE_STAMP_SCALE_GATE_NS = 5'000'000'000LL;

/// @brief Sensor configuration for Vanjee 750 / 760
struct VanjeeSensorConfiguration : public LidarConfigurationBase
{
  /// Multicast group to join ("" or "0.0.0.0" disables multicast).
  std::string multicast_ip{};
  /// UDP receive buffer size in bytes (SO_RCVBUF). 8MB：雷达每帧一簇 UDP 包
  /// 瞬时涌入（760 ~500 包/帧，10fps 四路并发），1MB(≈714包)在突发时刻溢出
  /// 丢包（内核 receive buffer errors 实测 461 包/s），解码丢帧 → concat 四源
  /// 凑不齐掉帧；8MB(≈5700包) 容纳 11 帧簇（2026-11-10 实车调优）
  uint32_t udp_socket_receive_buffer_size_bytes{8'000'000};
  /// UDP 轮询超时间隔（ms）：过短导致无包空转唤醒，过长放大停机等待上界
  int32_t polling_interval_ms{50};
  /// 是否采集接收/解码高精度调试耗时（仅在 publish.debug 为真时开启）
  bool enable_debug_timing{false};
  /// Azimuth window filter [deg], defaults to the full circle (no filtering).
  double azimuth_min_deg{0.0};
  double azimuth_max_deg{360.0};

  /// Port on the sensor that accepts DIFOP command frames (vendor
  /// `lidar_msop_port`; used only when send_difop is true).
  uint16_t sensor_difop_port{3333};
  /// Periodically send the vendor "set protocol version" DIFOP frame to the
  /// sensor (vendor SDK does this every second; only needed for sensors that
  /// must be held on the 0x01xx general protocol). Default off: sensors
  /// already configured by the vendor SDK keep their protocol setting.
  bool send_difop{false};
  /// 票 07 B1:PTP/TAI→UTC 的时间尺度换算,不是拟合补偿常数。750E 包内时戳
  /// 为 TAI,UTC = 包内 TAI − currentUtcOffset 37s(2017 年至今无闰秒),与
  /// GM 侧 ptp-eno1.conf 的 utc_offset 37 同源——驱动 −37.0 与 GM +37 是同一
  /// 换算边界的两侧。760A 视设备侧 utc_offset(web 只读查询)而定:=37 时
  /// 设备自换算输出 UTC、取 0;=0 时输出 TAI 同 750E、取 −37.0(rear 12-02
  /// 已改 0;front 翻转前须先只读核对其 utc_offset,勿按「760A 即 UTC」旧口径
  /// 对 utc_offset=0 的台取 0——会复现 rear 快 36.9s 形态)。字段默认 0.0;
  /// 生产 yaml 侧 left/right/rear 已于 2026-12-02 按用户授权配 true + −37.0,
  /// front 保持 false 待其证据(票 07 步 4)。
  double timestamp_offset_sec{0.0};
};

/// @brief Angle calibration tables for the Vanjee 750 (solid-state family).
/// @details The vendor CSVs (`Vanjee_750X_{VA,HA}.csv`) are 2-D tables in
/// degrees, row-major: table[line + margin][column + margin] holds the active
/// entry. Shipped tables: 750A 112x192, 750B 150x360, 750E 190x340, i.e.
/// (active + 40) in each dimension.
/// Sources: driver/vanjee_lidar_750_sdk/src/vanjee_driver/src/vanjee_driver/
/// driver/decoder/wlr750/decoder/decoder_vanjee_750.hpp (loadFromFile,
/// updateAngleAndTimestampInfoCallback).
struct VanjeeCalibrationConfiguration : public CalibrationConfigurationBase
{
  /// Horizontal angle (azimuth) table [deg], includes margin.
  std::vector<std::vector<float>> azimuth_deg{};
  /// Vertical angle (elevation) table [deg], includes margin.
  std::vector<std::vector<float>> elevation_deg{};

  size_t rows() const
  {
    return azimuth_deg.size();
  }
  size_t cols() const
  {
    return azimuth_deg.empty() ? 0 : azimuth_deg.front().size();
  }

  /// @brief Load HA/VA tables from the two vendor CSV files.
  /// @param horizontal_angle_file HA csv path (azimuth)
  /// @param vertical_angle_file VA csv path (elevation)
  /// @return The parsed calibration or an error message.
  static util::expected<VanjeeCalibrationConfiguration, std::string> from_files(
    const std::string & horizontal_angle_file, const std::string & vertical_angle_file)
  {
    VanjeeCalibrationConfiguration calibration;
    calibration.calibration_file = horizontal_angle_file + "," + vertical_angle_file;

    if (
      const auto azimuth_or_error = parse_csv(horizontal_angle_file);
      !azimuth_or_error.has_value()) {
      return azimuth_or_error.error();
    } else {
      calibration.azimuth_deg = std::move(azimuth_or_error.value());
    }

    if (
      const auto elevation_or_error = parse_csv(vertical_angle_file);
      !elevation_or_error.has_value()) {
      return elevation_or_error.error();
    } else {
      calibration.elevation_deg = std::move(elevation_or_error.value());
    }

    if (
      calibration.azimuth_deg.size() != calibration.elevation_deg.size() ||
      calibration.cols() != calibration.elevation_deg.front().size()) {
      return "HA/VA table dimensions differ: HA " +
             std::to_string(calibration.azimuth_deg.size()) + "x" +
             std::to_string(calibration.cols()) + " vs VA " +
             std::to_string(calibration.elevation_deg.size()) + "x" +
             std::to_string(calibration.elevation_deg.front().size());
    }

    return calibration;
  }

private:
  /// Plain CSV parser matching the vendor `loadFromFile`: comma separated
  /// doubles, one table row per line, trailing empty fields tolerated.
  static util::expected<std::vector<std::vector<float>>, std::string> parse_csv(
    const std::string & path)
  {
    std::ifstream file(path);
    if (!file.is_open()) {
      return "cannot open calibration file: " + path;
    }

    std::vector<std::vector<float>> table;
    std::string line;
    size_t line_no = 0;
    while (std::getline(file, line)) {
      ++line_no;
      if (line.empty()) continue;

      std::vector<float> row;
      row.reserve(400);
      std::stringstream line_stream(line);
      std::string cell;
      while (std::getline(line_stream, cell, ',')) {
        if (cell.empty()) continue;  // tolerate the trailing comma
        try {
          row.push_back(std::stof(cell));
        } catch (const std::exception &) {
          return "invalid value '" + cell + "' at " + path + ":" + std::to_string(line_no);
        }
      }
      if (row.empty()) continue;
      if (!table.empty() && row.size() != table.front().size()) {
        return "ragged row at " + path + ":" + std::to_string(line_no) + " (" +
               std::to_string(row.size()) + " values, expected " +
               std::to_string(table.front().size()) + ")";
      }
      table.push_back(std::move(row));
    }

    if (table.empty()) {
      return "empty calibration file: " + path;
    }
    return table;
  }
};

}  // namespace nebula::drivers

#endif  // VANJEE_COMMON__VANJEE_COMMON_HPP_
