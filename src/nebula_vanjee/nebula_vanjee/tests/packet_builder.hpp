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
// Synthetic Vanjee packet builders shared by the unit tests.

#ifndef VANJEE_TESTS__PACKET_BUILDER_HPP_
#define VANJEE_TESTS__PACKET_BUILDER_HPP_

#include <vanjee_decoders/vanjee_packet.hpp>

#include <cstring>
#include <functional>
#include <tuple>
#include <vector>

namespace vanjee_test
{

using namespace nebula::drivers;

struct HeaderSpec
{
  uint16_t packet_length = 0;
  uint16_t lidar_type = 0;  // 0x0201 for 760, 0x0101 for 750B
  uint16_t circle_id = 1;
  uint16_t total_pkt_num = 400;
  uint16_t pkt_id = 1;
  uint16_t operate_frequency = 1000;  // 10 Hz
  uint8_t echo_num = 1;
  uint16_t col_channel_num = 936;
  uint16_t row_channel_num = 192;
  uint16_t hor_resolution_mdeg = 150;
  uint8_t mirror_id = 1;
  uint16_t rpm = 60000;
  uint8_t data_block_packet_type = 1;
  uint16_t data_block_num_in_packet = 1;
  uint16_t valid_data_block_num_in_packet = 1;
  uint16_t row_channel_num_in_data_block = 192;
  uint16_t col_channel_num_in_data_block = 1;
  uint8_t distance_resolution_mm = 4;
  uint8_t clock_source = 0;
  uint32_t timestamp_s = 1'700'000'000u;
  uint32_t timestamp_ns = 123'456'789u;
  int16_t row_offset = 0;
  int16_t col_offset = 0;
  uint16_t info_flag = 0;
};

inline void put_le16(std::vector<uint8_t> & buffer, size_t offset, uint16_t value)
{
  buffer[offset] = value & 0xFF;
  buffer[offset + 1] = (value >> 8) & 0xFF;
}
inline void put_le32(std::vector<uint8_t> & buffer, size_t offset, uint32_t value)
{
  put_le16(buffer, offset, value & 0xFFFF);
  put_le16(buffer, offset + 2, (value >> 16) & 0xFFFF);
}

inline void write_header(std::vector<uint8_t> & packet, const HeaderSpec & spec, uint16_t protocol_version)
{
  packet[0] = 0xFF;
  packet[1] = 0xCC;
  put_le16(packet, 2, spec.packet_length);
  packet[4] = spec.lidar_type >> 8;
  packet[5] = spec.lidar_type & 0xFF;
  packet[6] = protocol_version >> 8;
  packet[7] = protocol_version & 0xFF;
  put_le16(packet, 8, spec.circle_id);
  put_le16(packet, 10, spec.total_pkt_num);
  put_le16(packet, 12, spec.pkt_id);
  put_le16(packet, 14, spec.operate_frequency);
  packet[16] = spec.echo_num;
  put_le16(packet, 17, spec.col_channel_num);
  put_le16(packet, 19, spec.row_channel_num);
  put_le16(packet, 21, spec.hor_resolution_mdeg);
  packet[25] = spec.mirror_id;
  put_le16(packet, 26, spec.rpm);
  packet[29] = spec.data_block_packet_type;
  put_le16(packet, 30, spec.data_block_num_in_packet);
  put_le16(packet, 32, spec.valid_data_block_num_in_packet);
  put_le16(packet, 34, spec.row_channel_num_in_data_block);
  put_le16(packet, 36, spec.col_channel_num_in_data_block);
  packet[38] = spec.distance_resolution_mm;
  packet[39] = spec.clock_source;
  put_le32(packet, 40, spec.timestamp_s);
  put_le32(packet, 44, spec.timestamp_ns);
  put_le16(packet, 48, static_cast<uint16_t>(spec.row_offset));
  put_le16(packet, 50, static_cast<uint16_t>(spec.col_offset));
  put_le16(packet, 64, spec.info_flag);
}

/// @param unit_fill callable(channel) -> (raw_distance, reflectivity, tag)
template <typename Fill>
std::vector<uint8_t> make_760_packet(
  const HeaderSpec & spec, uint16_t protocol_version, size_t block_size, size_t unit_size,
  const Fill & fill)
{
  std::vector<uint8_t> packet(VANJEE_MSOP_HEADER_SIZE + block_size + 2, 0);
  write_header(packet, spec, protocol_version);

  uint8_t * block = packet.data() + VANJEE_MSOP_HEADER_SIZE;
  block[0] = 0x01;  // start flag
  put_le16(packet, VANJEE_MSOP_HEADER_SIZE + 1, 321);   // azimuth_offset
  put_le16(packet, VANJEE_MSOP_HEADER_SIZE + 3, 150);   // elevation_offset

  for (uint16_t ch = 0; ch < VANJEE_760_CHANNELS_PER_BLOCK; ++ch) {
    const auto [distance, reflectivity, tag] = fill(ch);
    const size_t offset = VANJEE_MSOP_HEADER_SIZE + 5 + ch * unit_size;
    put_le16(packet, offset, distance);
    packet[offset + 2] = reflectivity;
    if (unit_size == 4) packet[offset + 3] = tag;
  }

  const size_t end = packet.size() - 2;
  packet[end] = 0xEE;
  packet[end + 1] = 0xEE;
  return packet;
}

inline std::vector<uint8_t> make_760_v1_1_packet(
  const HeaderSpec & spec,
  const std::function<std::tuple<uint16_t, uint8_t, uint8_t>(uint16_t)> & fill)
{
  return make_760_packet(
    spec, 0x0101, sizeof(vanjee_packet::Block760V1_1), 3,
    [&fill](uint16_t ch) { return fill(ch); });
}

inline std::vector<uint8_t> make_760_v1_132_packet(
  const HeaderSpec & spec,
  const std::function<std::tuple<uint16_t, uint8_t, uint8_t>(uint16_t)> & fill)
{
  return make_760_packet(
    spec, 0x0184, sizeof(vanjee_packet::Block760V1_132), 4,
    [&fill](uint16_t ch) { return fill(ch); });
}

inline std::vector<uint8_t> make_760_v1_0_packet(
  const HeaderSpec & spec,
  const std::function<std::tuple<uint16_t, uint8_t, uint8_t>(uint16_t)> & fill)
{
  return make_760_packet(
    spec, 0x0100, sizeof(vanjee_packet::Block760), 3,
    [&fill](uint16_t ch) { return fill(ch); });
}

inline std::vector<uint8_t> make_750_packet(
  const HeaderSpec & spec,
  const std::function<std::tuple<uint16_t, uint8_t>(uint16_t)> & fill)
{
  std::vector<uint8_t> packet(
    VANJEE_MSOP_HEADER_SIZE + sizeof(vanjee_packet::Block750) + 2, 0);
  write_header(packet, spec, 0x0100);

  uint8_t * block = packet.data() + VANJEE_MSOP_HEADER_SIZE;
  block[0] = 0x01;
  for (uint16_t unit = 0; unit < VANJEE_750_MAX_UNITS_PER_BLOCK; ++unit) {
    const auto [distance, reflectivity] = fill(unit);
    const size_t offset = VANJEE_MSOP_HEADER_SIZE + 5 + unit * 4;
    put_le16(packet, offset, distance);
    packet[offset + 2] = reflectivity;
    packet[offset + 3] = 0;  // confidence
  }

  const size_t end = packet.size() - 2;
  packet[end] = 0xEE;
  packet[end + 1] = 0xEE;
  return packet;
}

inline VanjeeSensorConfiguration make_config(
  SensorModel model, ReturnMode return_mode = ReturnMode::DUAL, bool use_sensor_time = true,
  double min_range = 0.0, double max_range = 300.0)
{
  VanjeeSensorConfiguration config;
  config.sensor_model = model;
  config.frame_id = "vanjee_lidar";
  config.host_ip = "0.0.0.0";
  config.sensor_ip = "192.168.10.20";
  config.data_port = 2001;
  config.return_mode = return_mode;
  config.use_sensor_time = use_sensor_time;
  config.min_range = min_range;
  config.max_range = max_range;
  return config;
}

}  // namespace vanjee_test

#endif  // VANJEE_TESTS__PACKET_BUILDER_HPP_
