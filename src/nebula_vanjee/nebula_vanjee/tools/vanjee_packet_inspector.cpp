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
// vanjee_packet_inspector — debugging aid for the Vanjee 750/760 UDP protocol.
//
// Usage:
//   vanjee_packet_inspector --udp <port> [--count N] [--channels K]
//       Listen on a UDP port and dump every MSOP packet.
//   vanjee_packet_inspector --file <path> --hex [--count N] [--channels K]
//       Read hex-encoded packets, one per line (whitespace-separated bytes).
//   vanjee_packet_inspector --file <path> --size <bytes> [--count N] [--channels K]
//       Read fixed-size raw packets concatenated in a binary file.
//
// Output: packet size, classification, full parsed header (66-byte general
// protocol), and the first K channels of the first data block with the
// angles the decoder would compute (760) or the table indices (750).

#include "vanjee_decoders/vanjee_760_constants.hpp"
#include "vanjee_decoders/vanjee_packet.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace
{

using namespace nebula::drivers;

const char * kind_name(vanjee_packet::PacketKind kind)
{
  switch (kind) {
    case vanjee_packet::PacketKind::MSOP_760_V1_0:
      return "760 V1_0 (proto 0x0100, block 581 B)";
    case vanjee_packet::PacketKind::MSOP_760_V1_1:
      return "760 V1_1 (proto 0x0101, block 653 B)";
    case vanjee_packet::PacketKind::MSOP_760_V1_132:
      return "760 V1_132 (proto 0x0184, block 773 B)";
    case vanjee_packet::PacketKind::MSOP_750:
      return "750 general (proto 0x0100/0x0102)";
    case vanjee_packet::PacketKind::DIFOP:
      return "DIFOP command frame (FF AA)";
    case vanjee_packet::PacketKind::MSOP_750A_XYZ:
      return "750A XYZ legacy (1384 B, NOT SUPPORTED)";
    case vanjee_packet::PacketKind::MSOP_750A_DISTANCE:
      return "750A distance legacy (1288 B, NOT SUPPORTED)";
    default:
      return "UNKNOWN";
  }
}

void print_header(const vanjee_packet::PacketHeader & h)
{
  std::cout << "  len=" << h.packet_length << " lidar_type=0x" << std::hex
            << std::setw(4) << std::setfill('0') << h.lidar_type << std::dec
            << " proto=0x" << std::hex << std::setw(4) << std::setfill('0')
            << h.protocol_version << std::dec << "\n"
            << "  circle=" << h.circle_id << " pkt " << h.pkt_id << "/"
            << h.total_pkt_num << " echo=" << static_cast<int>(h.echo_num) << "\n"
            << "  frame: rows(lines)=" << h.row_channel_num
            << " cols=" << h.col_channel_num << " operate_freq=" << h.operate_frequency
            << " (x0.01 Hz -> " << h.operate_frequency_hz() << " Hz)\n"
            << "  block: type=" << static_cast<int>(h.data_block_packet_type)
            << " num=" << h.data_block_num_in_packet
            << " valid=" << h.valid_data_block_num_in_packet
            << " row_ch=" << h.row_channel_num_in_data_block
            << " col_ch=" << h.col_channel_num_in_data_block << "\n"
            << "  hor_resolution=" << h.horizontal_resolution_mdeg << " mdeg/col ("
            << h.horizontal_resolution_mdeg * 0.001 << " deg) mirror="
            << static_cast<int>(h.mirror_id) << " rpm=" << h.rpm << "\n"
            << "  distance_resolution=" << static_cast<int>(h.distance_resolution_mm)
            << " mm  info_flag=0x" << std::hex << h.info_flag << std::dec
            << " (check bits " << ((h.info_flag >> 6) & 3) << ")\n"
            << "  offsets(row/col, 750): " << h.row_offset << "/" << h.col_offset << "\n";
  const uint64_t s = h.timestamp_ns / 1'000'000'000ULL;
  const uint64_t ns = h.timestamp_ns % 1'000'000'000ULL;
  std::cout << "  timestamp: clock_source=" << static_cast<int>(h.clock_source)
            << " " << s << "." << std::setw(9) << std::setfill('0') << ns
            << std::setfill(' ') << " (epoch s + ns, LE u32 pair @40)\n";
}

void print_block_sample(
  const std::vector<uint8_t> & packet, vanjee_packet::PacketKind kind,
  const vanjee_packet::PacketHeader & h, size_t channels)
{
  const size_t block_size = vanjee_packet::data_block_size(kind);
  const uint8_t * block = packet.data() + VANJEE_MSOP_HEADER_SIZE;
  const uint16_t azimuth_offset = vanjee_packet::le16(block + 1);
  const uint16_t elevation_offset = vanjee_packet::le16(block + 3);
  const uint32_t linear_block = (h.pkt_id - 1) * h.data_block_num_in_packet;
  const int32_t col_index = static_cast<int32_t>(linear_block / h.echo_num);
  const uint8_t echo = h.echo_num == 2 ? static_cast<uint8_t>(linear_block % 2 + 1) : 1;

  std::cout << "  block0: start_flag=0x" << std::hex
            << static_cast<int>(block[0]) << std::dec << " azimuth_offset="
            << azimuth_offset << " mdeg  elevation_offset=" << elevation_offset
            << " mdeg  -> col_index=" << col_index << " echo=" << static_cast<int>(echo)
            << "\n";

  const bool is_760 = kind == vanjee_packet::PacketKind::MSOP_760_V1_0 ||
                      kind == vanjee_packet::PacketKind::MSOP_760_V1_1 ||
                      kind == vanjee_packet::PacketKind::MSOP_760_V1_132;
  const float speed = h.rpm / 100.0f;

  const size_t n = std::min<size_t>(
    channels, is_760 ? vanjee_760::k_channels : h.row_channel_num_in_data_block);

  std::cout << "  ch | raw_dist | dist[m] | refl"
            << (is_760 ? " | az[mdeg] el[mdeg] | x/y/z [m] | t_off[ns] | ring" : "") << "\n";
  for (size_t ch = 0; ch < n; ++ch) {
    uint16_t raw = 0;
    uint8_t refl = 0;
    size_t unit_offset = 5;  // start_flag + two u16 offsets
    if (kind == vanjee_packet::PacketKind::MSOP_750) {
      const size_t idx = 5 + ch * 4;
      if (VANJEE_MSOP_HEADER_SIZE + idx + 4 > packet.size()) break;
      raw = vanjee_packet::le16(packet.data() + VANJEE_MSOP_HEADER_SIZE + idx);
      refl = packet.data()[VANJEE_MSOP_HEADER_SIZE + idx + 2];
    } else if (kind == vanjee_packet::PacketKind::MSOP_760_V1_0 ||
               kind == vanjee_packet::PacketKind::MSOP_760_V1_1) {
      const size_t idx = unit_offset + ch * 3;
      if (VANJEE_MSOP_HEADER_SIZE + idx + 3 > packet.size()) break;
      raw = vanjee_packet::le16(packet.data() + VANJEE_MSOP_HEADER_SIZE + idx);
      refl = packet.data()[VANJEE_MSOP_HEADER_SIZE + idx + 2];
    } else {  // V1_132
      const size_t idx = unit_offset + ch * 4;
      if (VANJEE_MSOP_HEADER_SIZE + idx + 4 > packet.size()) break;
      raw = vanjee_packet::le16(packet.data() + VANJEE_MSOP_HEADER_SIZE + idx);
      refl = packet.data()[VANJEE_MSOP_HEADER_SIZE + idx + 2];
    }

    const float distance = raw * h.distance_resolution_mm * 1e-3f;
    std::cout << std::setw(4) << ch << " | " << std::setw(8) << raw << " | "
              << std::setw(7) << std::fixed << std::setprecision(3) << distance << " | "
              << std::setw(4) << static_cast<int>(refl);

    if (is_760) {
      const int32_t rpm_offset = vanjee_760::time_sequence_offset_hor_angle(
        speed, static_cast<int>(ch) + 1);
      const int32_t theta =
        h.horizontal_resolution_mdeg * col_index + azimuth_offset + rpm_offset;
      const int32_t az = vanjee_packet::mod360000(60000 - static_cast<int64_t>(theta));
      const int32_t el = vanjee_packet::mod360000(
        vanjee_760::k_vertical_angles_mdeg[ch] + elevation_offset);
      const float az_rad = az * 1e-3f * static_cast<float>(M_PI) / 180.0f;
      const float el_rad = el * 1e-3f * static_cast<float>(M_PI) / 180.0f;
      const float xy = distance * std::cos(el_rad);
      std::cout << " | " << std::setw(6) << az << " " << std::setw(6) << el << " | "
                << std::setw(7) << xy * std::cos(az_rad) << " " << std::setw(7)
                << xy * std::sin(az_rad) << " " << std::setw(7)
                << distance * std::sin(el_rad) << " | " << std::setw(9)
                << vanjee_760::point_time_offset_ns(col_index, ch) << " | "
                << (ch + 1);
    } else {
      std::cout << "  (az/el from HA/VA tables at [row " << ch << " + off][col " << col_index
                << " + off])";
    }
    std::cout << "\n";
  }
  (void)block_size;
}

void inspect_packet(const std::vector<uint8_t> & packet, size_t channels)
{
  const auto kind = vanjee_packet::classify(packet.data(), packet.size());
  std::cout << "== packet size=" << packet.size() << " : " << kind_name(kind) << "\n";

  if (kind == vanjee_packet::PacketKind::DIFOP) {
    if (packet.size() >= 28) {
      std::cout << "  Length=" << ((packet[2] << 8) | packet[3]) << " -> frame "
                << (((packet[2] << 8) | packet[3]) + 4) << " B"
                << " CheckType=" << static_cast<int>(packet[10]) << " DeviceType=0x"
                << std::hex << static_cast<int>(packet[13]) << std::dec
                << static_cast<int>(packet[14]) << " MainCmd=0x" << std::hex
                << static_cast<int>(packet[24]) << std::dec << " SubCmd=0x" << std::hex
                << static_cast<int>(packet[25]) << std::dec << "\n";
    }
    return;
  }

  if (
    kind == vanjee_packet::PacketKind::UNKNOWN ||
    kind == vanjee_packet::PacketKind::MSOP_750A_XYZ ||
    kind == vanjee_packet::PacketKind::MSOP_750A_DISTANCE) {
    std::cout << "  (no further decode)\n";
    return;
  }

  if (!vanjee_packet::validate_tail_and_checksum(packet.data(), packet.size())) {
    std::cout << "  !! FAILED tail/checksum validation\n";
    return;
  }

  const auto header = vanjee_packet::parse_header(packet.data());
  print_header(header);
  print_block_sample(packet, kind, header, channels);
}

std::vector<uint8_t> parse_hex_line(const std::string & line)
{
  std::vector<uint8_t> bytes;
  std::istringstream stream(line);
  std::string token;
  while (stream >> token) {
    if (token.size() > 2) continue;
    try {
      bytes.push_back(static_cast<uint8_t>(std::stoul(token, nullptr, 16)));
    } catch (const std::exception &) {
      break;
    }
  }
  return bytes;
}

}  // namespace

int main(int argc, char ** argv)
{
  std::string file_path;
  uint16_t udp_port = 0;
  size_t fixed_size = 0;
  size_t count = 0;   // 0 = unlimited
  size_t channels = 8;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    const auto next = [&]() -> std::string {
      return (i + 1 < argc) ? argv[++i] : "";
    };
    if (arg == "--udp") {
      udp_port = static_cast<uint16_t>(std::stoul(next()));
    } else if (arg == "--file") {
      file_path = next();
    } else if (arg == "--size") {
      fixed_size = std::stoul(next());
    } else if (arg == "--hex") {
      // no-op: hex mode is the default for --file without --size
    } else if (arg == "--count") {
      count = std::stoul(next());
    } else if (arg == "--channels") {
      channels = std::stoul(next());
    } else if (arg == "--help" || arg == "-h") {
      std::cout
        << "vanjee_packet_inspector\n"
        << "  --udp <port>          live UDP listen\n"
        << "  --file <path>         packet file (--size N raw, or --hex per line)\n"
        << "  --size <bytes>        fixed record size for raw files\n"
        << "  --hex                 hex-encoded packets, one per line (with --file)\n"
        << "  --count <n>           stop after n packets\n"
        << "  --channels <k>        channels to dump per block (default 8)\n";
      return 0;
    } else {
      std::cerr << "unknown argument: " << arg << " (see --help)\n";
      return 1;
    }
  }

  size_t seen = 0;
  const auto limit_reached = [&]() { return count != 0 && seen >= count; };

  if (udp_port != 0) {
    const int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
      perror("socket");
      return 1;
    }
    int reuse = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(udp_port);
    if (bind(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {
      perror("bind");
      close(fd);
      return 1;
    }
    std::cout << "listening on UDP " << udp_port << " (Ctrl-C to stop)\n";
    std::vector<uint8_t> buffer(2048);
    while (!limit_reached()) {
      const ssize_t n = recv(fd, buffer.data(), buffer.size(), 0);
      if (n <= 0) continue;
      ++seen;
      inspect_packet(std::vector<uint8_t>(buffer.data(), buffer.data() + n), channels);
    }
    close(fd);
    return 0;
  }

  if (file_path.empty()) {
    std::cerr << "nothing to do: pass --udp or --file (see --help)\n";
    return 1;
  }

  std::ifstream file(file_path, std::ios::binary);
  if (!file.is_open()) {
    std::cerr << "cannot open " << file_path << "\n";
    return 1;
  }

  if (fixed_size != 0) {
    std::vector<uint8_t> record(fixed_size);
    while (!limit_reached() && file.read(reinterpret_cast<char *>(record.data()), fixed_size)) {
      ++seen;
      inspect_packet(record, channels);
    }
    if (file.gcount() != 0) {
      std::cout << "(trailing " << file.gcount() << " bytes ignored)\n";
    }
  } else {
    std::string line;
    while (!limit_reached() && std::getline(file, line)) {
      if (line.empty()) continue;
      const auto packet = parse_hex_line(line);
      if (packet.size() < 2) continue;
      ++seen;
      inspect_packet(packet, channels);
    }
  }
  return 0;
}
