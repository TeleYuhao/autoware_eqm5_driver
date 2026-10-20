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
// Decoder for the Vanjee 750 solid-state family (750B / 750E) on the "general
// protocol" V1.0 (protocol versions 0x0100 / 0x0102, preamble 0xFFCC).
//
// Per-point math, from the vendor open implementation:
// driver/vanjee_lidar_750_sdk/.../wlr750/decoder/decoder_vanjee_750.hpp
//   - angle lookup (updateAngleAndTimestampInfoCallback:604-646):
//       hor = (HA[row+row_off+20][col+col_off+20]*1000 + 270000) % 360000  [mdeg]
//       ver =  VA[row+row_off+20][col+col_off+20]                          [deg]
//     with row_off/col_off = signed 16-bit from reserved_field_2_[0..3],
//     clamped to ±20.
//   - XYZ (decoder_packet_general_version_base.hpp:456-459):
//       dxy = d·cos(ver); x = dxy·cos(hor); y = dxy·sin(hor); z = d·sin(ver)
//   - distance (line 428): raw × distance_resolution [mm] × 1e-3
//   - ring (line 642): channel + first_line_id_ (first_line_id_ = 1)
//   - per-point time (initLdLuminousMoment:279-294): points share one
//     timestamp per group of 4 columns:
//       group_period = (1/f_Hz) / (frame_cols/4)   [integer divisions]
//       offset(col)  = (col/4) * group_period
//
// The CSV tables contain a 20-entry margin per side; the active region is
// (table_rows - 40) x (table_cols - 40). The deployed 750E uses
// Vanjee_750E_{VA,HA}.csv (190x340 → 150 active lines x 300 columns), which
// matches the fixed 150-unit data block.

#ifndef VANJEE_DECODERS__VANJEE_DECODER_750_HPP_
#define VANJEE_DECODERS__VANJEE_DECODER_750_HPP_

#include "vanjee_decoders/vanjee_decoder_base.hpp"

#include <cmath>

namespace nebula::drivers
{

class Vanjee750Decoder : public VanjeeDecoderBase
{
public:
  Vanjee750Decoder(
    const std::shared_ptr<const VanjeeSensorConfiguration> & config,
    std::shared_ptr<const VanjeeCalibrationConfiguration> calibration)
  : VanjeeDecoderBase(config), calibration_(std::move(calibration))
  {
  }

private:
  bool accepts(vanjee_packet::PacketKind kind) const override
  {
    return kind == vanjee_packet::PacketKind::MSOP_750;
  }

  bool decode_blocks(
    const std::vector<uint8_t> & packet, vanjee_packet::PacketKind /*kind*/,
    const vanjee_packet::PacketHeader & header) override
  {
    if (header.data_block_packet_type != 1) {
      return true;
    }
    if (!calibration_ || calibration_->rows() == 0) {
      return false;  // cannot decode without HA/VA tables
    }

    // Offsets carried in the packet, clamped to ±20 (vendor lines 604-619).
    const int row_offset = clamp(calibration_->rows(), header.row_offset);
    const int col_offset = clamp(calibration_->cols(), header.col_offset);

    const uint32_t group_period_ns = luminous_group_period_ns(header);

    const uint16_t blocks_to_decode =
      header.valid_data_block_num_in_packet < header.data_block_num_in_packet
        ? header.valid_data_block_num_in_packet
        : header.data_block_num_in_packet;

    for (uint16_t block_idx = 0; block_idx < blocks_to_decode; ++block_idx) {
      const size_t block_offset =
        VANJEE_MSOP_HEADER_SIZE + block_idx * sizeof(vanjee_packet::Block750);
      if (block_offset + sizeof(vanjee_packet::Block750) > packet.size()) {
        break;
      }
      const auto * block =
        reinterpret_cast<const vanjee_packet::Block750 *>(packet.data() + block_offset);

      const uint32_t linear_block =
        (header.pkt_id - 1) * header.data_block_num_in_packet + block_idx;
      const int32_t col_index = static_cast<int32_t>(linear_block / header.echo_num);
      const uint8_t echo =
        header.echo_num == 2 ? static_cast<uint8_t>(linear_block % 2 + 1) : 1;

      const uint16_t units = header.row_channel_num_in_data_block *
                             header.col_channel_num_in_data_block;
      const uint16_t unit_limit = units < VANJEE_750_MAX_UNITS_PER_BLOCK
                                    ? units
                                    : VANJEE_750_MAX_UNITS_PER_BLOCK;

      for (uint16_t unit_idx = 0; unit_idx < unit_limit; ++unit_idx) {
        const auto & unit = block->units[unit_idx];
        const uint16_t raw_distance =
          vanjee_packet::le16(reinterpret_cast<const uint8_t *>(&unit.distance));

        // data_unit loop is channel-major: channel = row index
        const int32_t row_index = unit_idx;

        if (raw_distance == 0) {
          continue;
        }

        const float distance = raw_distance * header.distance_resolution_mm * 1e-3f;
        if (!distance_in_range(distance) || !echo_published(echo)) {
          continue;
        }

        // Margin-aware table lookup (vendor line 636-640).
        const size_t table_row = clamp_index(
          static_cast<int64_t>(row_index) + row_offset + VANJEE_750_TABLE_MARGIN,
          calibration_->rows());
        const size_t table_col = clamp_index(
          static_cast<int64_t>(col_index) + col_offset + VANJEE_750_TABLE_MARGIN,
          calibration_->cols());

        const float horizontal_deg = calibration_->azimuth_deg[table_row][table_col];
        const float elevation_deg = calibration_->elevation_deg[table_row][table_col];

        // Vendor: (int32_t)(HA*1000 + 270000) % 360000 — the sum is
        // non-negative for the shipped tables; use positive modulo anyway.
        const int32_t azimuth_mdeg = vanjee_packet::mod360000(
          static_cast<int64_t>(horizontal_deg * 1000.0F) + 270000);
        // Vendor getPoint: (uint32_t)(VA*1e3 + 360000) % 360000.
        const int32_t elevation_mdeg = vanjee_packet::mod360000(
          static_cast<int64_t>(elevation_deg * 1000.0F) + 360000);

        if (!azimuth_published(static_cast<uint32_t>(azimuth_mdeg), false)) {
          continue;
        }

        const auto azimuth_rad = static_cast<float>(azimuth_mdeg * 1e-3 * M_PI / 180.0);
        const auto elevation_rad =
          static_cast<float>(elevation_mdeg * 1e-3 * M_PI / 180.0);

        // Vendor luminous model: one timestamp per group of 4 columns.
        const auto time_offset_ns =
          static_cast<uint32_t>((col_index / 4) * group_period_ns);

        frame()->emplace_back(make_point(
          distance, azimuth_rad, elevation_rad, unit.reflectivity,
          static_cast<uint16_t>(row_index + 1), echo, time_offset_ns));
      }
    }
    return true;
  }

  /// Vendor: offset = 1.0 / operate_frequency_hz / (col_channel_num / 4),
  /// both divisions with C integer semantics on the frame column count.
  static uint32_t luminous_group_period_ns(const vanjee_packet::PacketHeader & header)
  {
    const double frequency_hz = header.operate_frequency_hz();
    if (frequency_hz <= 0.0 || header.col_channel_num < 4) {
      return 0;
    }
    const double group_period_s =
      1.0 / frequency_hz / (header.col_channel_num / 4);
    return static_cast<uint32_t>(group_period_s * 1e9);
  }

  static int clamp(size_t /*table_size*/, int16_t offset)
  {
    if (offset > VANJEE_750_TABLE_MARGIN) return VANJEE_750_TABLE_MARGIN;
    if (offset < -VANJEE_750_TABLE_MARGIN) return -VANJEE_750_TABLE_MARGIN;
    return offset;
  }

  static size_t clamp_index(int64_t index, size_t size)
  {
    if (index < 0) return 0;
    if (static_cast<uint64_t>(index) >= size) return size - 1;
    return static_cast<size_t>(index);
  }

  std::shared_ptr<const VanjeeCalibrationConfiguration> calibration_;
};

}  // namespace nebula::drivers

#endif  // VANJEE_DECODERS__VANJEE_DECODER_750_HPP_
