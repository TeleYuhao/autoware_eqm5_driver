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
// Decoder for the Vanjee 760 (192-line mechanical LiDAR), "general protocol"
// versions 0x0100 / 0x0101 / 0x0184.
//
// Per-point math, verified against BOTH vendor implementations:
//  - 760 SDK (deployed on the vehicle, closed-source filter but open decode):
//    decoder_vanjee_760.hpp:690-748 — θ = hor_res·col + azimuth_offset +
//    rpm_offset(line); intermediate x' = d·cosV·sinH', y' = d·cosV·cosH' with
//    H' = (θ + 300000) mdeg, then final x = y', y = -x'.
//  - 750 SDK open decoder: decoder_vanjee_760.hpp:446-447 —
//    az = (60000 - θ + 360000) % 360000, then x = d·cosV·cos(az),
//    y = d·cosV·sin(az), z = d·sinV.
//  These are algebraically identical (cos(θ-60°) = cos(60°-θ), and
//  -sin(θ-60°) = sin(60°-θ)); the open formula is used here.
//
// Deviation from the vendor (deliberate, documented): the vendor feeds points
// into libVanJeeLaser760Filter (noise/rain/crosstalk post-filter, closed
// source). This decoder publishes the unfiltered points — the values the
// vendor filter receives — which is what the Autoware pipeline expects
// (Autoware applies its own filtering).

#ifndef VANJEE_DECODERS__VANJEE_DECODER_760_HPP_
#define VANJEE_DECODERS__VANJEE_DECODER_760_HPP_

#include "vanjee_decoders/vanjee_760_constants.hpp"
#include "vanjee_decoders/vanjee_decoder_base.hpp"

#include <cmath>

namespace nebula::drivers
{

class Vanjee760Decoder : public VanjeeDecoderBase
{
public:
  explicit Vanjee760Decoder(const std::shared_ptr<const VanjeeSensorConfiguration> & config)
  : VanjeeDecoderBase(config)
  {
  }

private:
  bool accepts(vanjee_packet::PacketKind kind) const override
  {
    return kind == vanjee_packet::PacketKind::MSOP_760_V1_0 ||
           kind == vanjee_packet::PacketKind::MSOP_760_V1_1 ||
           kind == vanjee_packet::PacketKind::MSOP_760_V1_132;
  }

  bool decode_blocks(
    const std::vector<uint8_t> & packet, vanjee_packet::PacketKind kind,
    const vanjee_packet::PacketHeader & header) override
  {
    if (header.data_block_packet_type != 1) {
      return true;  // not point data (vendor ignores as well)
    }

    const size_t block_size = vanjee_packet::data_block_size(kind);
    const uint16_t blocks_to_decode =
      header.valid_data_block_num_in_packet < header.data_block_num_in_packet
        ? header.valid_data_block_num_in_packet
        : header.data_block_num_in_packet;

    const float speed = header.rpm / 100.0f;  // vendor: rpm/100.0
    const uint16_t row_channels =
      header.row_channel_num_in_data_block < vanjee_760::k_channels
        ? header.row_channel_num_in_data_block
        : vanjee_760::k_channels;

    for (uint16_t block_idx = 0; block_idx < blocks_to_decode; ++block_idx) {
      const size_t block_offset = VANJEE_MSOP_HEADER_SIZE + block_idx * block_size;
      // Note: the vendor 760 SDK re-reads block 0 for every index (never
      // advances the pointer, decoder_vanjee_760.hpp:659). Blocks are
      // advanced here — the correct interpretation used by the 750 SDK
      // generic decoder; identical while valid_data_block_num == 1.
      if (block_offset + block_size > packet.size()) {
        break;
      }
      const uint8_t * block = packet.data() + block_offset;
      const uint16_t azimuth_offset = vanjee_packet::le16(block + 1);
      const uint16_t elevation_offset = vanjee_packet::le16(block + 3);

      // Column and echo index of this block (vendor formula, e.g. 760 SDK
      // decodeMsopPktProtocolV1_132:663-688).
      const uint32_t linear_block =
        (header.pkt_id - 1) * header.data_block_num_in_packet + block_idx;
      const int32_t col_index = static_cast<int32_t>(linear_block / header.echo_num);
      const uint8_t echo =
        header.echo_num == 2 ? static_cast<uint8_t>(linear_block % 2 + 1) : 1;

      for (uint16_t channel = 0; channel < row_channels; ++channel) {
        uint16_t raw_distance = 0;
        uint8_t reflectivity = 0;
        switch (kind) {
          case vanjee_packet::PacketKind::MSOP_760_V1_0: {
            const auto * unit =
              reinterpret_cast<const vanjee_packet::Block760 *>(block)->units + channel;
            raw_distance = vanjee_packet::le16(
              reinterpret_cast<const uint8_t *>(&unit->distance));
            reflectivity = unit->reflectivity;
            break;
          }
          case vanjee_packet::PacketKind::MSOP_760_V1_1: {
            const auto * block_v11 =
              reinterpret_cast<const vanjee_packet::Block760V1_1 *>(block);
            const auto * unit = block_v11->units + channel;
            raw_distance = vanjee_packet::le16(
              reinterpret_cast<const uint8_t *>(&unit->distance));
            reflectivity = unit->reflectivity;
            break;
          }
          case vanjee_packet::PacketKind::MSOP_760_V1_132: {
            const auto * unit =
              reinterpret_cast<const vanjee_packet::Block760V1_132 *>(block)->units +
              channel;
            raw_distance = vanjee_packet::le16(
              reinterpret_cast<const uint8_t *>(&unit->distance));
            reflectivity = unit->reflectivity;
            break;
          }
          default:
            return false;
        }

        if (raw_distance == 0) {
          continue;  // no return
        }

        const float distance = raw_distance * header.distance_resolution_mm * 1e-3f;
        if (!distance_in_range(distance) || !echo_published(echo)) {
          continue;
        }

        // Azimuth: θ = hor_res·col + azimuth_offset + rpm line offset, then
        // mirrored into the ROS frame: az = 60000 - θ (mod 360000) mdeg.
        const int32_t rpm_offset = vanjee_760::time_sequence_offset_hor_angle(
          speed, static_cast<int>(channel) + 1);
        const int32_t raw_azimuth_mdeg = static_cast<int32_t>(
          static_cast<int64_t>(header.horizontal_resolution_mdeg) * col_index +
          azimuth_offset + rpm_offset);
        const int32_t azimuth_mdeg =
          vanjee_packet::mod360000(60000 - static_cast<int64_t>(raw_azimuth_mdeg));
        const int32_t elevation_mdeg = vanjee_packet::mod360000(
          static_cast<int64_t>(vanjee_760::k_vertical_angles_mdeg[channel]) +
          elevation_offset);

        // Vendor export filters on the mirrored angle; pass the un-mirrored
        // azimuth and let the base mirror it (760 semantics).
        if (!azimuth_published(static_cast<uint32_t>(azimuth_mdeg), true)) {
          continue;
        }

        const auto azimuth_rad = static_cast<float>(azimuth_mdeg * 1e-3 * M_PI / 180.0);
        const auto elevation_rad =
          static_cast<float>(elevation_mdeg * 1e-3 * M_PI / 180.0);

        frame()->emplace_back(make_point(
          distance, azimuth_rad, elevation_rad, reflectivity,
          static_cast<uint16_t>(channel + 1), echo,
          static_cast<uint32_t>(vanjee_760::point_time_offset_ns(col_index, channel))));
      }
    }
    return true;
  }
};

}  // namespace nebula::drivers

#endif  // VANJEE_DECODERS__VANJEE_DECODER_760_HPP_
