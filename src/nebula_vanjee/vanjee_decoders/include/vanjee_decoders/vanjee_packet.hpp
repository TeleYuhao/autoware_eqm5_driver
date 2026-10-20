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
// Vanjee "general protocol" V1.x MSOP packet definitions.
//
// Wire format (little-endian multi-byte scalars unless noted), verified
// against the vendor SDKs (read-only reference):
//  - 760 SDK: driver/vanjee_lidar_760_sdk/src/vanjee_driver/src/vanjee_driver/
//      driver/decoder/wlr760/decoder/decoder_vanjee_760.hpp:53-210 (structs),
//      :346-369 (magic / protocol version dispatch)
//  - 750 SDK: driver/vanjee_lidar_750_sdk/src/vanjee_driver/src/vanjee_driver/
//      driver/decoder/decoder_packet_base/decoder_packet_general_version_base.hpp:53-101
//      (V1_0 header), decoder/wlr750/decoder/decoder_vanjee_750.hpp:218-232
//      (750 data block), decoder.hpp:393-428 (CRC16/BCC)
//
// Header layout (66 bytes):
//   off  0: magic[2] = 0xFF 0xCC
//   off  2: u16 len
//   off  4: lidar_type[2] (big-endian assembly: 0x0101=750B, 0x0201=760)
//   off  6: protocol_version[2] (big-endian: 0x0100 / 0x0101 / 0x0184)
//   off  8: u16 circle_id
//   off 10: u16 total_pkt_num
//   off 12: u16 pkt_id
//   off 14: u16 operate_frequency (unit 0.01 Hz)
//   off 16: u8  echo_num (1 or 2)
//   off 17: u16 col_channel_num  (frame columns)
//   off 19: u16 row_channel_num  (frame lines)
//   off 21: u8  reserved1[8]  ([0..1] u16 hor_resolution LE [0.001 deg/col],
//                              [4] mirror_id, [5..6] u16 rpm LE)
//   off 29: DataBlockInfo (10 bytes)
//   off 39: TimestampInfo (9 bytes: u8 clock_source, u32 second, u32 nanosecond)
//   off 48: u8  reserved2[16] ([0..1] i16 row_offset, [2..3] i16 col_offset; 750)
//   off 64: u16 info_flag (bits 0-1 imu, 2-3 func-safety, 4-5 cyber, 6-7 check)
//   off 66: data blocks, then optional IMU/FuncSafe/CyberSec sections,
//           optional check[2], tail[2] = 0xEE 0xEE.

#ifndef VANJEE_DECODERS__VANJEE_PACKET_HPP_
#define VANJEE_DECODERS__VANJEE_PACKET_HPP_

#include <vanjee_common/vanjee_common.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace nebula::drivers::vanjee_packet
{

// ---------------------------------------------------------------------------
// Little-endian scalar readers (host-endianness independent)
// ---------------------------------------------------------------------------
inline uint16_t le16(const uint8_t * p)
{
  return static_cast<uint16_t>(p[0] | (p[1] << 8));
}
inline uint32_t le32(const uint8_t * p)
{
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}
inline int16_t sle16(const uint8_t * p)
{
  return static_cast<int16_t>(le16(p));
}
/// Positive modulo (vendor uses C++ `%` on non-negative values; this is
/// equivalent for those inputs and safe for negative ones).
inline int32_t mod360000(int64_t value)
{
  return static_cast<int32_t>(((value % 360000) + 360000) % 360000);
}

// ---------------------------------------------------------------------------
// Raw wire structs (packed). Scalars are read explicitly via le16/le32 so the
// code does not depend on host endianness.
// ---------------------------------------------------------------------------
#pragma pack(push, 1)

/// 750 data unit: 4 bytes. (decoder_vanjee_750.hpp:220-224)
struct Unit750
{
  uint16_t distance;    ///< raw, scale = header distance_resolution_mm
  uint8_t reflectivity;
  uint8_t confidence;
};

/// 750 data block: start flag + 4 reserved + up to 150 units (fixed 605 B).
/// (decoder_vanjee_750.hpp:226-230)
struct Block750
{
  uint8_t start_flag;
  uint8_t reserved[4];
  Unit750 units[VANJEE_750_MAX_UNITS_PER_BLOCK];
};
static_assert(sizeof(Unit750) == 4, "750 unit must be 4 bytes");
static_assert(sizeof(Block750) == 605, "750 block must be 605 bytes");

/// 760 data unit, protocol 0x0100 / 0x0101: 3 bytes.
struct Unit760
{
  uint16_t distance;  ///< raw, 4 mm per LSB
  uint8_t reflectivity;
};
static_assert(sizeof(Unit760) == 3, "760 unit must be 3 bytes");

/// 760 data block, protocol 0x0100: 5 + 192*3 = 581 bytes.
struct Block760
{
  uint8_t start_flag;
  uint16_t azimuth_offset;   ///< 0.001 deg, LE
  uint16_t elevation_offset; ///< 0.001 deg, LE
  Unit760 units[VANJEE_760_CHANNELS_PER_BLOCK];
};
static_assert(sizeof(Block760) == 581, "760 V1_0 block must be 581 bytes");

/// 760 data block, protocol 0x0101: adds 72 bytes of 3-bit packed confidence.
/// (decoder_vanjee_760.hpp:122-128, 760 SDK)
struct Block760V1_1
{
  uint8_t start_flag;
  uint16_t azimuth_offset;
  uint16_t elevation_offset;
  Unit760 units[VANJEE_760_CHANNELS_PER_BLOCK];
  uint8_t confidence[72];
};
static_assert(sizeof(Block760V1_1) == 653, "760 V1_1 block must be 653 bytes");

/// 760 data unit, protocol 0x0184 ("V1_132"): 4 bytes, tag bit7 = ground flag.
struct Unit760V1_132
{
  uint16_t distance;
  uint8_t reflectivity;
  uint8_t tag;
};
static_assert(sizeof(Unit760V1_132) == 4, "760 V1_132 unit must be 4 bytes");

/// 760 data block, protocol 0x0184: 5 + 192*4 = 773 bytes.
struct Block760V1_132
{
  uint8_t start_flag;
  uint16_t azimuth_offset;
  uint16_t elevation_offset;
  Unit760V1_132 units[VANJEE_760_CHANNELS_PER_BLOCK];
};
static_assert(sizeof(Block760V1_132) == 773, "760 V1_132 block must be 773 bytes");

#pragma pack(pop)

// ---------------------------------------------------------------------------
// Parsed header
// ---------------------------------------------------------------------------
/// Parsed "general protocol" header (all multi-byte fields already decoded).
struct PacketHeader
{
  uint16_t packet_length{};       ///< `len` field
  uint16_t lidar_type{};          ///< big-endian pair: 0x0101=750B, 0x0201=760
  uint16_t protocol_version{};    ///< 0x0100 | 0x0101 | 0x0184
  uint16_t circle_id{};
  uint16_t total_pkt_num{};
  uint16_t pkt_id{};
  uint16_t operate_frequency{};   ///< 0.01 Hz unit
  uint8_t echo_num{};             ///< 1 or 2
  uint16_t col_channel_num{};     ///< frame columns
  uint16_t row_channel_num{};     ///< frame lines
  uint16_t horizontal_resolution_mdeg{}; ///< reserved1[0..1] LE
  uint8_t mirror_id{};            ///< reserved1[4]
  uint16_t rpm{};                 ///< reserved1[5..6] LE
  uint8_t data_block_packet_type{};      ///< 1 = point data
  uint16_t data_block_num_in_packet{};
  uint16_t valid_data_block_num_in_packet{};
  uint16_t row_channel_num_in_data_block{};
  uint16_t col_channel_num_in_data_block{};
  uint8_t distance_resolution_mm{};
  uint8_t clock_source{};
  uint64_t timestamp_ns{};        ///< second * 1e9 + nanosecond
  int16_t row_offset{};           ///< reserved2[0..1] (750)
  int16_t col_offset{};           ///< reserved2[2..3] (750)
  uint16_t info_flag{};

  /// Operate frequency in Hz, truncated like the vendor
  /// (`(uint16_t)(operate_frequency_ * 0.01)`).
  double operate_frequency_hz() const
  {
    return static_cast<uint16_t>(operate_frequency * 0.01);
  }
};

/// @brief Parse the 66-byte header from a raw packet buffer.
inline PacketHeader parse_header(const uint8_t * packet)
{
  PacketHeader h;
  h.packet_length = le16(packet + 2);
  h.lidar_type = static_cast<uint16_t>((packet[4] << 8) | packet[5]);
  h.protocol_version = static_cast<uint16_t>((packet[6] << 8) | packet[7]);
  h.circle_id = le16(packet + 8);
  h.total_pkt_num = le16(packet + 10);
  h.pkt_id = le16(packet + 12);
  h.operate_frequency = le16(packet + 14);
  h.echo_num = packet[16];
  h.col_channel_num = le16(packet + 17);
  h.row_channel_num = le16(packet + 19);
  h.horizontal_resolution_mdeg = le16(packet + 21);
  h.mirror_id = packet[25];
  h.rpm = le16(packet + 26);
  h.data_block_packet_type = packet[29];
  h.data_block_num_in_packet = le16(packet + 30);
  h.valid_data_block_num_in_packet = le16(packet + 32);
  h.row_channel_num_in_data_block = le16(packet + 34);
  h.col_channel_num_in_data_block = le16(packet + 36);
  h.distance_resolution_mm = packet[38];
  h.clock_source = packet[39];
  const uint32_t seconds = le32(packet + 40);
  const uint32_t nanoseconds = le32(packet + 44);
  h.timestamp_ns = static_cast<uint64_t>(seconds) * 1'000'000'000ULL + nanoseconds;
  h.row_offset = sle16(packet + 48);
  h.col_offset = sle16(packet + 50);
  h.info_flag = le16(packet + 64);
  return h;
}

// ---------------------------------------------------------------------------
// Packet classification
// ---------------------------------------------------------------------------
enum class PacketKind : uint8_t
{
  MSOP_760_V1_0,       ///< 0xFFCC + protocol 0x0100 (block 581 B)
  MSOP_760_V1_1,       ///< 0xFFCC + protocol 0x0101 (block 653 B)
  MSOP_760_V1_132,     ///< 0xFFCC + protocol 0x0184 (block 773 B)
  MSOP_750,            ///< 0xFFCC + protocol 0x0100/0x0102, 750 block
  DIFOP,               ///< 0xFFAA ... 0xEEEE command frame
  MSOP_750A_XYZ,       ///< 0xFFCC, 1384 bytes (legacy, unsupported)
  MSOP_750A_DISTANCE,  ///< 0xFFDD, 1288 bytes (legacy, unsupported)
  UNKNOWN,
};

/// Size of one data block for the given kind.
inline size_t data_block_size(PacketKind kind)
{
  switch (kind) {
    case PacketKind::MSOP_760_V1_0:
      return sizeof(Block760);
    case PacketKind::MSOP_760_V1_1:
      return sizeof(Block760V1_1);
    case PacketKind::MSOP_760_V1_132:
      return sizeof(Block760V1_132);
    case PacketKind::MSOP_750:
      return sizeof(Block750);
    default:
      return 0;
  }
}

/// @brief Classify a raw datagram by magic bytes and (for MSOP) protocol
/// version, mirroring the vendor dispatch:
///  - 760 SDK decoder_vanjee_760.hpp:346-369 (0xFFCC + 0x0101/0x0184)
///  - 750 SDK decoder_packet_base.hpp:78-99 + decoder_vanjee_750.hpp:378-405
///    (0xFFCC + lidar_type/protocol_version, legacy 0xFFDD/1384/1288)
inline PacketKind classify(const uint8_t * packet, size_t size)
{
  if (size < 2) return PacketKind::UNKNOWN;

  const uint16_t magic = static_cast<uint16_t>((packet[0] << 8) | packet[1]);
  if (magic == 0xFFAA) return PacketKind::DIFOP;

  if (magic == 0xFFDD) {
    return size == 1288 ? PacketKind::MSOP_750A_DISTANCE : PacketKind::UNKNOWN;
  }

  if (magic != 0xFFCC) return PacketKind::UNKNOWN;

  if (size == 1384) return PacketKind::MSOP_750A_XYZ;

  if (size < VANJEE_MSOP_HEADER_SIZE) return PacketKind::UNKNOWN;

  const uint16_t protocol_version =
    static_cast<uint16_t>((packet[6] << 8) | packet[7]);
  const uint16_t lidar_type =
    static_cast<uint16_t>((packet[4] << 8) | packet[5]);

  const bool is_760 =
    lidar_type == 0x0201 || (lidar_type == 0 && protocol_version >= 0x0101);
  // The 760 SDK does not check lidar_type; current 760 firmware sends
  // protocol 0x0101/0x0184. The older open decoder (750 SDK) routes by
  // lidar_type. Accept both, preferring the explicit lidar_type field.

  if (is_760) {
    switch (protocol_version) {
      case 0x0100:
        return PacketKind::MSOP_760_V1_0;
      case 0x0101:
        return PacketKind::MSOP_760_V1_1;
      case 0x0184:
        return PacketKind::MSOP_760_V1_132;
      default:
        return PacketKind::UNKNOWN;
    }
  }

  if (protocol_version == 0x0100 || protocol_version == 0x0102) {
    return PacketKind::MSOP_750;
  }
  return PacketKind::UNKNOWN;
}

// ---------------------------------------------------------------------------
// Checksums (vendor algorithms, transcribed)
// ---------------------------------------------------------------------------

/// BCC (XOR) over [start, end) — vendor decoder.hpp:393-401.
inline uint8_t check_bcc(const uint8_t * packet, size_t start, size_t end)
{
  uint8_t bcc = 0x00;
  for (size_t i = start; i < end; ++i) {
    bcc ^= packet[i];
  }
  return bcc;
}

/// CRC16-CCITT (table-driven) over [start, end) — vendor decoder.hpp:404-428.
/// Same table the vendor ships; identical results bit-for-bit.
inline uint16_t check_crc16(const uint8_t * packet, size_t start, size_t end)
{
  static const uint16_t crctab[256] = {
    0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50A5, 0x60C6, 0x70E7, 0x8108,
    0x9129, 0xA14A, 0xB16B, 0xC18C, 0xD1AD, 0xE1CE, 0xF1EF, 0x1231, 0x0210,
    0x3273, 0x2252, 0x52B5, 0x4294, 0x72F7, 0x62D6, 0x9339, 0x8318, 0xB37B,
    0xA35A, 0xD3BD, 0xC39C, 0xF3FF, 0xE3DE, 0x2462, 0x3443, 0x0420, 0x1401,
    0x64E6, 0x74C7, 0x44A4, 0x5485, 0xA56A, 0xB54B, 0x8528, 0x9509, 0xE5EE,
    0xF5CF, 0xC5AC, 0xD58D, 0x3653, 0x2672, 0x1611, 0x0630, 0x76D7, 0x66F6,
    0x5695, 0x46B4, 0xB75B, 0xA77A, 0x9719, 0x8738, 0xF7DF, 0xE7FE, 0xD79D,
    0xC7BC, 0x48C4, 0x58E5, 0x6886, 0x78A7, 0x0840, 0x1861, 0x2802, 0x3823,
    0xC9CC, 0xD9ED, 0xE98E, 0xF9AF, 0x8948, 0x9969, 0xA90A, 0xB92B, 0x5AF5,
    0x4AD4, 0x7AB7, 0x6A96, 0x1A71, 0x0A50, 0x3A33, 0x2A12, 0xDBFD, 0xCBDC,
    0xFBBF, 0xEB9E, 0x9B79, 0x8B58, 0xBB3B, 0xAB1A, 0x6CA6, 0x7C87, 0x4CE4,
    0x5CC5, 0x2C22, 0x3C03, 0x0C60, 0x1C41, 0xEDAE, 0xFD8F, 0xCDEC, 0xDDCD,
    0xAD2A, 0xBD0B, 0x8D68, 0x9D49, 0x7E97, 0x6EB6, 0x5ED5, 0x4EF4, 0x3E13,
    0x2E32, 0x1E51, 0x0E70, 0xFF9F, 0xEFBE, 0xDFDD, 0xCFFC, 0xBF1B, 0xAF3A,
    0x9F59, 0x8F78, 0x9188, 0x81A9, 0xB1CA, 0xA1EB, 0xD10C, 0xC12D, 0xF14E,
    0xE16F, 0x1080, 0x00A1, 0x30C2, 0x20E3, 0x5004, 0x4025, 0x7046, 0x6067,
    0x83B9, 0x9398, 0xA3FB, 0xB3DA, 0xC33D, 0xD31C, 0xE37F, 0xF35E, 0x02B1,
    0x1290, 0x22F3, 0x32D2, 0x4235, 0x5214, 0x6277, 0x7256, 0xB5EA, 0xA5CB,
    0x95A8, 0x8589, 0xF56E, 0xE54F, 0xD52C, 0xC50D, 0x34E2, 0x24C3, 0x14A0,
    0x0481, 0x7466, 0x6447, 0x5424, 0x4405, 0xA7DB, 0xB7FA, 0x8799, 0x97B8,
    0xE75F, 0xF77E, 0xC71D, 0xD73C, 0x26D3, 0x36F2, 0x0691, 0x16B0, 0x6657,
    0x7676, 0x4615, 0x5634, 0xD94C, 0xC96D, 0xF90E, 0xE92F, 0x99C8, 0x89E9,
    0xB98A, 0xA9AB, 0x5844, 0x4865, 0x7806, 0x6827, 0x18C0, 0x08E1, 0x3882,
    0x28A3, 0xCB7D, 0xDB5C, 0xEB3F, 0xFB1E, 0x8BF9, 0x9BD8, 0xABBB, 0xBB9A,
    0x4A75, 0x5A54, 0x6A37, 0x7A16, 0x0AF1, 0x1AD0, 0x2AB3, 0x3A92, 0xFD2E,
    0xED0F, 0xDD6C, 0xCD4D, 0xBDAA, 0xAD8B, 0x9DE8, 0x8DC9, 0x7C26, 0x6C07,
    0x5C64, 0x4C45, 0x3CA2, 0x2C83, 0x1CE0, 0x0CC1, 0xEF1F, 0xFF3E, 0xCF5D,
    0xDF7C, 0xAF9B, 0xBFBA, 0x8FD9, 0x9FF8, 0x6E17, 0x7E36, 0x4E55, 0x5E74,
    0x2E93, 0x3EB2, 0x0ED1, 0x1EF0};

  uint16_t crc16 = 0x00;
  for (size_t i = start; i < end; ++i) {
    crc16 = static_cast<uint16_t>(crctab[(crc16 >> 8) ^ packet[i]] ^ (crc16 << 8));
  }
  return crc16;
}

/// @brief Validate tail (0xEE 0xEE) and the optional checksum section.
/// Mirrors vendor decoder_packet_general_version_base.hpp:286-316.
/// @return true when the packet passes all enabled checks.
inline bool validate_tail_and_checksum(const uint8_t * packet, size_t size)
{
  if (size < VANJEE_MSOP_HEADER_SIZE + 2) return false;

  if (packet[size - 2] != VANJEE_FRAME_TAIL[0] || packet[size - 1] != VANJEE_FRAME_TAIL[1]) {
    return false;
  }

  const uint16_t info_flag = le16(packet + 64);
  const uint8_t check_flag = (info_flag >> 6) & 0x03;
  if (check_flag == 0 || size < VANJEE_MSOP_HEADER_SIZE + 4) return true;

  const uint16_t stored = le16(packet + size - 4);
  if (check_flag == 2) {  // CRC16 over [2, size-4)
    return check_crc16(packet, 2, size - 4) == stored;
  }
  if (check_flag == 3) {  // BCC over [2, size-4), stored in check_[1] (size-3)
    // vendor decoder_packet_general_version_base.hpp:310 compares
    // checkInfo.check_[1]: the deployed 750E firmware keeps check_[0]
    // (size-4) zeroed and stores the BCC in check_[1].
    return check_bcc(packet, 2, size - 4) == static_cast<uint8_t>(stored >> 8);
  }
  return true;  // check_flag == 1: section present but data invalid → vendor skips
}

// ---------------------------------------------------------------------------
// 760 V1_1 confidence extraction (3-bit packed, vendor 760 SDK :462-471)
// ---------------------------------------------------------------------------
inline uint8_t unpack_confidence_v1_1(const uint8_t * confidence_bytes, size_t channel)
{
  const size_t bit_index = channel * 3;
  const size_t byte_index = bit_index / 8;
  const size_t bit_offset = bit_index % 8;
  uint8_t value = (confidence_bytes[byte_index] >> bit_offset) & 0x07;
  if (bit_offset > 5) {
    value |= (confidence_bytes[byte_index + 1] << (8 - bit_offset)) & 0x07;
  }
  return value & 0x03;  // vendor keeps only the low 2 bits
}

}  // namespace nebula::drivers::vanjee_packet

#endif  // VANJEE_DECODERS__VANJEE_PACKET_HPP_
