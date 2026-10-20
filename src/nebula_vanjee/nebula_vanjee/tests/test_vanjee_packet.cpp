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
// Packet-layer unit tests: classification, header parsing (field offsets),
// tail/checksum validation, CRC16 against the standard CCITT-FALSE check
// value, and the 760 V1_1 confidence unpacking.

#include "packet_builder.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numeric>

namespace
{

using namespace nebula::drivers;
using vanjee_packet::PacketKind;

TEST(VanjeePacket, ClassifyDispatch)
{
  auto spec = vanjee_test::HeaderSpec{};
  spec.lidar_type = 0x0201;

  EXPECT_EQ(
    vanjee_packet::classify(
      vanjee_test::make_760_v1_1_packet(spec, [](uint16_t) {
        return std::make_tuple(1000, 42, 0);
      }).data(), 66 + 653 + 2),
    PacketKind::MSOP_760_V1_1);

  EXPECT_EQ(
    vanjee_packet::classify(
      vanjee_test::make_760_v1_132_packet(spec, [](uint16_t) {
        return std::make_tuple(1000, 42, 1);
      }).data(), 66 + 773 + 2),
    PacketKind::MSOP_760_V1_132);

  EXPECT_EQ(
    vanjee_packet::classify(
      vanjee_test::make_760_v1_0_packet(spec, [](uint16_t) {
        return std::make_tuple(1000, 42, 0);
      }).data(), 66 + 581 + 2),
    PacketKind::MSOP_760_V1_0);

  auto spec750 = vanjee_test::HeaderSpec{};
  spec750.lidar_type = 0x0101;
  spec750.row_channel_num_in_data_block = 150;
  EXPECT_EQ(
    vanjee_packet::classify(
      vanjee_test::make_750_packet(spec750, [](uint16_t) {
        return std::make_tuple(500, 33);
      }).data(), 66 + 605 + 2),
    PacketKind::MSOP_750);

  // DIFOP frames share the UDP port
  const std::vector<uint8_t> difop{0xFF, 0xAA, 0x00, 0x1C};
  EXPECT_EQ(vanjee_packet::classify(difop.data(), difop.size()), PacketKind::DIFOP);

  // 750A legacy formats are recognized but unsupported
  std::vector<uint8_t> legacy_xyz(1384, 0);
  legacy_xyz[0] = 0xFF;
  legacy_xyz[1] = 0xCC;
  EXPECT_EQ(
    vanjee_packet::classify(legacy_xyz.data(), legacy_xyz.size()),
    PacketKind::MSOP_750A_XYZ);

  std::vector<uint8_t> garbage{0x12, 0x34};
  EXPECT_EQ(vanjee_packet::classify(garbage.data(), garbage.size()), PacketKind::UNKNOWN);
}

TEST(VanjeePacket, HeaderFieldOffsets)
{
  auto spec = vanjee_test::HeaderSpec{};
  spec.lidar_type = 0x0201;
  spec.circle_id = 7;
  spec.total_pkt_num = 401;
  spec.pkt_id = 123;
  spec.echo_num = 2;
  spec.col_channel_num = 936;
  spec.row_channel_num = 192;
  spec.hor_resolution_mdeg = 150;
  spec.rpm = 60000;
  spec.row_offset = -3;
  spec.col_offset = 5;
  const auto packet = vanjee_test::make_760_v1_1_packet(spec, [](uint16_t) {
    return std::make_tuple(1, 1, 0);
  });

  const auto header = vanjee_packet::parse_header(packet.data());
  EXPECT_EQ(header.lidar_type, 0x0201);
  EXPECT_EQ(header.protocol_version, 0x0101);
  EXPECT_EQ(header.circle_id, 7u);
  EXPECT_EQ(header.total_pkt_num, 401u);
  EXPECT_EQ(header.pkt_id, 123u);
  EXPECT_EQ(header.echo_num, 2u);
  EXPECT_EQ(header.col_channel_num, 936u);
  EXPECT_EQ(header.row_channel_num, 192u);
  EXPECT_EQ(header.horizontal_resolution_mdeg, 150u);
  EXPECT_EQ(header.mirror_id, 1u);
  EXPECT_EQ(header.rpm, 60000u);
  EXPECT_EQ(header.row_channel_num_in_data_block, 192u);
  EXPECT_EQ(header.distance_resolution_mm, 4u);
  EXPECT_EQ(header.row_offset, -3);
  EXPECT_EQ(header.col_offset, 5);
  EXPECT_EQ(
    header.timestamp_ns,
    1'700'000'000ULL * 1'000'000'000ULL + 123'456'789ULL);
  EXPECT_DOUBLE_EQ(header.operate_frequency_hz(), 10.0);
}

TEST(VanjeePacket, Crc16MatchesCcittFalseCheckValue)
{
  // The vendor table CRC is CRC-16/XMODEM (poly 0x1021, init 0x0000, MSB
  // first, no reflection, no xorout); its published check value for
  // "123456789" is 0x31C3. Verified against an independent bit-wise
  // implementation below.
  const std::vector<uint8_t> data{'1', '2', '3', '4', '5', '6', '7', '8', '9'};

  // Independent bitwise reference (poly 0x1021, init 0, MSB-first)
  uint16_t reference = 0x0000;
  for (const auto byte : data) {
    reference ^= static_cast<uint16_t>(byte) << 8;
    for (int bit = 0; bit < 8; ++bit) {
      if (reference & 0x8000) {
        reference = static_cast<uint16_t>((reference << 1) ^ 0x1021);
      } else {
        reference = static_cast<uint16_t>(reference << 1);
      }
    }
  }
  EXPECT_EQ(reference, 0x31C3);

  EXPECT_EQ(vanjee_packet::check_crc16(data.data(), 0, data.size()), reference);
  EXPECT_EQ(vanjee_packet::check_crc16(nullptr, 0, 0), 0);
}

TEST(VanjeePacket, BccIsXorFold)
{
  const std::vector<uint8_t> data{0x01, 0x02, 0x04, 0x08};
  EXPECT_EQ(vanjee_packet::check_bcc(data.data(), 0, data.size()), 0x0F);
  const std::vector<uint8_t> data2{0xFF, 0x00, 0xFF};
  EXPECT_EQ(vanjee_packet::check_bcc(data2.data(), 0, data2.size()), 0x00);
}

TEST(VanjeePacket, TailAndChecksumValidation)
{
  auto spec = vanjee_test::HeaderSpec{};
  auto packet = vanjee_test::make_760_v1_1_packet(spec, [](uint16_t) {
    return std::make_tuple(1, 1, 0);
  });

  // info_flag = 0: only the tail is checked
  EXPECT_TRUE(vanjee_packet::validate_tail_and_checksum(packet.data(), packet.size()));

  // corrupted tail
  auto bad = packet;
  bad[bad.size() - 1] = 0x00;
  EXPECT_FALSE(vanjee_packet::validate_tail_and_checksum(bad.data(), bad.size()));

  // CRC16 section: info_flag bits 6-7 = 2, check at size-4
  auto with_crc = packet;
  vanjee_test::put_le16(with_crc, 64, 2u << 6);
  const uint16_t crc = vanjee_packet::check_crc16(with_crc.data(), 2, with_crc.size() - 4);
  vanjee_test::put_le16(with_crc, with_crc.size() - 4, crc);
  EXPECT_TRUE(vanjee_packet::validate_tail_and_checksum(with_crc.data(), with_crc.size()));

  // flip one byte in the CRC-protected range
  with_crc[100] ^= 0x01;
  EXPECT_FALSE(vanjee_packet::validate_tail_and_checksum(with_crc.data(), with_crc.size()));

  // BCC section: info_flag bits 6-7 = 3, BCC stored in check_[1] (size-3).
  // The deployed 750E firmware keeps check_[0] (size-4) zeroed; the vendor
  // compares check_[1] (decoder_packet_general_version_base.hpp:310). The
  // pre-fix validator compared check_[0] and rejected ~99.6% of real packets.
  auto with_bcc = packet;
  vanjee_test::put_le16(with_bcc, 64, 3u << 6);
  with_bcc[with_bcc.size() - 4] = 0x00;
  with_bcc[with_bcc.size() - 3] =
    vanjee_packet::check_bcc(with_bcc.data(), 2, with_bcc.size() - 4);
  EXPECT_TRUE(vanjee_packet::validate_tail_and_checksum(with_bcc.data(), with_bcc.size()));

  // flip one byte in the BCC-protected range
  with_bcc[100] ^= 0x01;
  EXPECT_FALSE(vanjee_packet::validate_tail_and_checksum(with_bcc.data(), with_bcc.size()));
}

TEST(VanjeePacket, ConfidenceUnpackingV1_1)
{
  // 3 bits per channel packed LSB-first; the vendor keeps 2 bits.
  std::array<uint8_t, 72> raw{};
  // channel 0 = 0b101 -> &3 = 1; channel 1 = 0b011 -> &3 = 3
  raw[0] = 0b011'101;  // bits 0-2 = 101, bits 3-5 = 011
  EXPECT_EQ(vanjee_packet::unpack_confidence_v1_1(raw.data(), 0), 1);
  EXPECT_EQ(vanjee_packet::unpack_confidence_v1_1(raw.data(), 1), 3);
  // channel spanning a byte boundary: bit_offset 6 -> second byte involved
  raw[0] = 0b11'000000;  // bits 6-7 = 11
  raw[1] = 0b1'0000000;  // bit 0 = 1 -> channel 2 = 0b111 -> &3 = 3
  EXPECT_EQ(vanjee_packet::unpack_confidence_v1_1(raw.data(), 2), 3);
}

TEST(VanjeePacket, StructSizesMatchVendorLayout)
{
  EXPECT_EQ(sizeof(vanjee_packet::Block760), 581u);
  EXPECT_EQ(sizeof(vanjee_packet::Block760V1_1), 653u);
  EXPECT_EQ(sizeof(vanjee_packet::Block760V1_132), 773u);
  EXPECT_EQ(sizeof(vanjee_packet::Block750), 605u);
}

}  // namespace
