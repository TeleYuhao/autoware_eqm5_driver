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
// Numerical cross-check of the Nebula 760 decoder against the VENDOR
// formulas, transcribed here directly from the vendor 760 SDK
// (decoder_vanjee_760.hpp, decodeMsopPktProtocolV1_132, lines 663-748) with
// its original algebraic shape — including the intermediate (x', y') frame
// and the final axis remap x = y', y = -x'. If the Nebula decoder agrees
// with this reference on synthetic packets, both implementations produce
// identical points for identical packets.

#include "packet_builder.hpp"

#include <vanjee_decoders/vanjee_760_constants.hpp>
#include <vanjee_decoders/vanjee_decoder_760.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <memory>

namespace
{

using namespace nebula::drivers;

/// Vendor reference for one channel of one 760 packet, computed with the
/// exact expressions of the 760 SDK (see file header).
struct VendorReference760
{
  static double cos_mdeg(int32_t mdeg)
  {
    return std::cos(mdeg * 1e-3 * M_PI / 180.0);
  }
  static double sin_mdeg(int32_t mdeg)
  {
    return std::sin(mdeg * 1e-3 * M_PI / 180.0);
  }

  /// Vendor: h_offset = speed * k * 1e-3 (int32 truncation), 760 SDK :373-385
  static int32_t rpm_offset(float speed, int line)
  {
    int32_t h_offset = 0;
    if ((line >= 25 && line <= 48) || (line >= 169 && line <= 192)) {
      h_offset = speed * 126 * 1e-3;
    } else if ((line >= 73 && line <= 96) || (line >= 121 && line <= 144)) {
      h_offset = speed * 252 * 1e-3;
    } else if ((line >= 49 && line <= 72) || (line >= 97 && line <= 120)) {
      h_offset = speed * 216 * 1e-3;
    } else if ((line >= 1 && line <= 24) || (line >= 145 && line <= 168)) {
      h_offset = speed * 342 * 1e-3;
    }
    return h_offset;
  }

  /// Full vendor point computation (double precision, like the .so input
  /// values; the vendor LUT uses 0.001 deg steps so allow small tolerance).
  static void compute(
    const vanjee_packet::PacketHeader & h, uint16_t azimuth_offset,
    uint16_t elevation_offset, int32_t col_index, uint16_t channel, uint16_t raw_distance,
    double & x, double & y, double & z, double & azimuth_mdeg, double & elevation_mdeg,
    double & distance_m, uint64_t & time_offset_ns)
  {
    const float speed = h.rpm / 100.0f;
    const int32_t rpm_off = rpm_offset(speed, channel + 1);
    // 760 SDK :701-703
    const int32_t hor_angle_y =
      ((h.horizontal_resolution_mdeg * col_index + azimuth_offset + rpm_off) + 30000 + 270000) %
      360000;
    // 760 SDK :704
    const int32_t ver_angle =
      (vanjee_760::k_vertical_angles_mdeg[channel] + elevation_offset + 360000) % 360000;

    const double distance = raw_distance * h.distance_resolution_mm * 1e-3;
    // 760 SDK :719-724 (intermediate frame x' = d cosV sinH, y' = d cosV cosH)
    const double cos_ride_sin = cos_mdeg(ver_angle) * sin_mdeg(hor_angle_y);
    const double cos_rid_cos = cos_mdeg(ver_angle) * cos_mdeg(hor_angle_y);
    const double sin_rid = sin_mdeg(ver_angle);
    const double x_intermediate = distance * cos_ride_sin;
    const double y_intermediate = distance * cos_rid_cos;
    // 760 SDK :574-576 remap on output
    x = y_intermediate;
    y = -x_intermediate;
    z = distance * sin_rid;

    azimuth_mdeg = hor_angle_y;
    elevation_mdeg = ver_angle;
    distance_m = distance;

    // Vendor luminous table (initLdLuminousMoment :283-301)
    const double period = 8.33333e-5;
    const double moment = col_index * period + channel * (period / 192.0);
    time_offset_ns = static_cast<uint64_t>(moment * 1e9);
  }
};

class Vanjee760DecoderTest : public ::testing::Test
{
protected:
  struct CapturedScan
  {
    NebulaPointCloudPtr points;
    double timestamp_s;
  };

  std::vector<CapturedScan> scans_;

  std::shared_ptr<Vanjee760Decoder> make_decoder(VanjeeSensorConfiguration config)
  {
    auto decoder = std::make_shared<Vanjee760Decoder>(
      std::make_shared<VanjeeSensorConfiguration>(config));
    decoder->set_pointcloud_callback(
      [this](const NebulaPointCloudPtr & points, double timestamp_s) {
        scans_.push_back(CapturedScan{points, timestamp_s});
      });
    return decoder;
  }
};

TEST_F(Vanjee760DecoderTest, V1_132MatchesVendorFormulas)
{
  // max_range 260 m: ch 7 (260.004 m) is dropped, ch 6 (240 m) is kept
  auto decoder = make_decoder(
    vanjee_test::make_config(SensorModel::VANJEE_760, ReturnMode::DUAL, true, 0.0, 260.0));

  auto spec = vanjee_test::HeaderSpec{};
  spec.lidar_type = 0x0201;
  spec.pkt_id = 10;
  spec.total_pkt_num = 10;  // close the scan with this packet
  spec.hor_resolution_mdeg = 150;
  spec.rpm = 60000;

  const auto packet = vanjee_test::make_760_v1_132_packet(spec, [](uint16_t ch) {
    // distinct non-trivial distances incl. out-of-range and zero values
    if (ch == 5) return std::make_tuple<uint16_t, uint8_t, uint8_t>(0, 0, 0);      // no return
    if (ch == 6) return std::make_tuple<uint16_t, uint8_t, uint8_t>(60000, 9, 0);  // 240 m < 260 ok
    if (ch == 7) return std::make_tuple<uint16_t, uint8_t, uint8_t>(65001, 9, 0);  // 260.004 m > 260
    return std::make_tuple<uint16_t, uint8_t, uint8_t>(1000 + ch * 37, 40 + (ch % 60), 0x80);
  });

  const auto result = decoder->unpack(packet, 0);
  ASSERT_TRUE(result.metadata_or_error.has_value());
  EXPECT_TRUE(result.metadata_or_error.value().did_scan_complete);  // pkt 10 of 10

  const auto header = vanjee_packet::parse_header(packet.data());
  const int32_t col_index = (spec.pkt_id - 1) * 1 / 1;

  ASSERT_EQ(scans_[0].points->size(), 192u - 2u);  // ch 5 (zero) and 7 (range) dropped

  const auto & points = *scans_[0].points;
  size_t out_idx = 0;
  for (uint16_t ch = 0; ch < 192; ++ch) {
    if (ch == 5 || ch == 7) continue;

    const uint16_t raw_distance =
      (ch == 6) ? 60000 : static_cast<uint16_t>(1000 + ch * 37);
    double x = 0, y = 0, z = 0, az_mdeg = 0, el_mdeg = 0, dist = 0;
    uint64_t t_off = 0;
    VendorReference760::compute(
      header, 321, 150, col_index, ch, raw_distance, x, y, z, az_mdeg, el_mdeg, dist, t_off);

    const auto & point = points[out_idx++];
    // float pipeline vs double reference: 1e-3 m / mdeg-level tolerance
    EXPECT_NEAR(point.x, x, 1e-3) << "ch " << ch;
    EXPECT_NEAR(point.y, y, 1e-3) << "ch " << ch;
    EXPECT_NEAR(point.z, z, 1e-3) << "ch " << ch;
    EXPECT_NEAR(point.distance, dist, 1e-4) << "ch " << ch;
    // azimuth compared separately below (vendor reports an intermediate angle)
    EXPECT_NEAR(point.elevation, el_mdeg * 1e-3 * M_PI / 180.0, 1e-5) << "ch " << ch;
    const uint8_t expected_intensity =
      (ch == 6) ? 9 : static_cast<uint8_t>(40 + (ch % 60));
    EXPECT_EQ(point.intensity, expected_intensity) << "ch " << ch;
    EXPECT_EQ(point.channel, ch + 1) << "ch " << ch;  // vendor ring is 1-based
    EXPECT_EQ(point.return_type, static_cast<uint8_t>(ReturnType::FIRST)) << "ch " << ch;
    // vendor luminous table: uint64 truncation of the double
    EXPECT_EQ(point.time_stamp, static_cast<uint32_t>(t_off)) << "ch " << ch;
    // NOTE: the vendor's res->hor_angle carries the INTERMEDIATE angle
    // H' = theta + 300000 mdeg, not the ROS-frame azimuth. Nebula reports
    // the physical azimuth 60000 - theta (x/y/z are identical either way,
    // verified above). Compare against the physical azimuth:
    const int32_t rpm_off =
      VendorReference760::rpm_offset(header.rpm / 100.0f, ch + 1);
    const int32_t theta =
      header.horizontal_resolution_mdeg * col_index + 321 + rpm_off;
    const int32_t physical_az_mdeg = ((60000 - theta) % 360000 + 360000) % 360000;
    EXPECT_NEAR(point.azimuth, physical_az_mdeg * 1e-3 * M_PI / 180.0, 1e-5)
      << "ch " << ch;
  }
}

TEST_F(Vanjee760DecoderTest, V1_1MatchesVendorFormulas)
{
  auto decoder = make_decoder(vanjee_test::make_config(SensorModel::VANJEE_760));

  auto spec = vanjee_test::HeaderSpec{};
  spec.lidar_type = 0x0201;
  spec.pkt_id = 77;
  spec.total_pkt_num = 77;  // close with this packet
  spec.rpm = 30000;

  const auto packet = vanjee_test::make_760_v1_1_packet(spec, [](uint16_t ch) {
    return std::make_tuple<uint16_t, uint8_t, uint8_t>(25000 + ch, ch % 128, 0);
  });

  ASSERT_TRUE(decoder->unpack(packet, 0).metadata_or_error.has_value());
  ASSERT_EQ(scans_[0].points->size(), 192u);

  const auto header = vanjee_packet::parse_header(packet.data());
  const int32_t col_index = spec.pkt_id - 1;
  const auto & points = *scans_[0].points;
  for (uint16_t ch = 0; ch < 192; ++ch) {
    double x = 0, y = 0, z = 0, az_mdeg = 0, el_mdeg = 0, dist = 0;
    uint64_t t_off = 0;
    VendorReference760::compute(
      header, 321, 150, col_index, ch, 25000 + ch, x, y, z, az_mdeg, el_mdeg, dist, t_off);
    EXPECT_NEAR(points[ch].x, x, 1e-3);
    EXPECT_NEAR(points[ch].y, y, 1e-3);
    EXPECT_NEAR(points[ch].z, z, 1e-3);
    EXPECT_NEAR(points[ch].distance, dist, 1e-4);
  }
}

TEST_F(Vanjee760DecoderTest, V1_0LegacyProtocolDecodes)
{
  auto decoder = make_decoder(vanjee_test::make_config(SensorModel::VANJEE_760));

  auto spec = vanjee_test::HeaderSpec{};
  spec.lidar_type = 0x0201;
  spec.pkt_id = 1;
  spec.total_pkt_num = 1;  // close with this packet
  const auto packet = vanjee_test::make_760_v1_0_packet(spec, [](uint16_t) {
    return std::make_tuple<uint16_t, uint8_t, uint8_t>(5000, 7, 0);
  });

  ASSERT_TRUE(decoder->unpack(packet, 0).metadata_or_error.has_value());
  ASSERT_EQ(scans_[0].points->size(), 192u);
  // 5000 * 4 mm = 20 m
  EXPECT_NEAR(scans_[0].points->at(0).distance, 20.0, 1e-4);
}

TEST_F(Vanjee760DecoderTest, ScanCompletesAtTotalPktNum)
{
  auto decoder = make_decoder(vanjee_test::make_config(SensorModel::VANJEE_760));

  auto spec = vanjee_test::HeaderSpec{};
  spec.lidar_type = 0x0201;
  spec.circle_id = 1;
  spec.total_pkt_num = 3;
  spec.timestamp_s = 1'700'000'010u;
  spec.timestamp_ns = 500'000'000u;

  for (uint16_t pkt = 1; pkt <= 3; ++pkt) {
    spec.pkt_id = pkt;
    const auto packet = vanjee_test::make_760_v1_1_packet(spec, [](uint16_t ch) {
      return std::make_tuple<uint16_t, uint8_t, uint8_t>(3000 + ch, 10, 0);
    });
    const auto result = decoder->unpack(packet, 0);
    ASSERT_TRUE(result.metadata_or_error.has_value());
    EXPECT_EQ(result.metadata_or_error.value().did_scan_complete, pkt == 3);
  }

  ASSERT_EQ(scans_.size(), 1u);
  EXPECT_EQ(scans_[0].points->size(), 3u * 192u);
  // scan stamp = sensor time of the first packet (ts_first_point semantics)
  EXPECT_DOUBLE_EQ(scans_[0].timestamp_s, 1'700'000'010.5);
}

TEST_F(Vanjee760DecoderTest, CircleLossDropsPartialScan)
{
  auto decoder = make_decoder(vanjee_test::make_config(SensorModel::VANJEE_760));

  auto spec = vanjee_test::HeaderSpec{};
  spec.lidar_type = 0x0201;
  spec.circle_id = 1;
  spec.total_pkt_num = 100;
  spec.pkt_id = 5;
  auto packet = vanjee_test::make_760_v1_1_packet(spec, [](uint16_t) {
    return std::make_tuple<uint16_t, uint8_t, uint8_t>(3000, 10, 0);
  });
  ASSERT_TRUE(decoder->unpack(packet, 0).metadata_or_error.has_value());
  ASSERT_TRUE(scans_.empty());

  // circle jumps 1 -> 4: loss, partial scan dropped
  spec.circle_id = 4;
  spec.pkt_id = 8;
  packet = vanjee_test::make_760_v1_1_packet(spec, [](uint16_t) {
    return std::make_tuple<uint16_t, uint8_t, uint8_t>(3000, 10, 0);
  });
  ASSERT_TRUE(decoder->unpack(packet, 0).metadata_or_error.has_value());
  EXPECT_TRUE(scans_.empty());
}

TEST_F(Vanjee760DecoderTest, CircleAdvanceClosesScanEarly)
{
  auto decoder = make_decoder(vanjee_test::make_config(SensorModel::VANJEE_760));

  auto spec = vanjee_test::HeaderSpec{};
  spec.lidar_type = 0x0201;
  spec.circle_id = 1;
  spec.total_pkt_num = 100;
  spec.pkt_id = 5;
  auto packet = vanjee_test::make_760_v1_1_packet(spec, [](uint16_t) {
    return std::make_tuple<uint16_t, uint8_t, uint8_t>(3000, 10, 0);
  });
  ASSERT_TRUE(decoder->unpack(packet, 0).metadata_or_error.has_value());

  // circle 1 -> 2 without reaching pkt 100: vendor publishes the partial scan
  spec.circle_id = 2;
  spec.pkt_id = 1;
  packet = vanjee_test::make_760_v1_1_packet(spec, [](uint16_t) {
    return std::make_tuple<uint16_t, uint8_t, uint8_t>(3000, 10, 0);
  });
  ASSERT_TRUE(decoder->unpack(packet, 0).metadata_or_error.has_value());
  ASSERT_EQ(scans_.size(), 1u);
  EXPECT_EQ(scans_[0].points->size(), 192u);  // only packet 5's points
}

TEST_F(Vanjee760DecoderTest, DualReturnEchoSelection)
{
  // echo_num=2: consecutive packets carry echo 1 then echo 2
  auto decoder = make_decoder(vanjee_test::make_config(SensorModel::VANJEE_760, ReturnMode::DUAL));

  auto spec = vanjee_test::HeaderSpec{};
  spec.lidar_type = 0x0201;
  spec.circle_id = 1;
  spec.total_pkt_num = 2;
  spec.echo_num = 2;

  spec.pkt_id = 1;
  auto p1 = vanjee_test::make_760_v1_1_packet(spec, [](uint16_t) {
    return std::make_tuple<uint16_t, uint8_t, uint8_t>(3000, 10, 0);
  });
  spec.pkt_id = 2;
  auto p2 = vanjee_test::make_760_v1_1_packet(spec, [](uint16_t) {
    return std::make_tuple<uint16_t, uint8_t, uint8_t>(4000, 20, 0);
  });

  ASSERT_TRUE(decoder->unpack(p1, 0).metadata_or_error.has_value());
  ASSERT_TRUE(decoder->unpack(p2, 0).metadata_or_error.has_value());
  ASSERT_EQ(scans_.size(), 1u);
  ASSERT_EQ(scans_[0].points->size(), 2u * 192u);
  // both echoes share col_index 0 but differ in return type and distance
  EXPECT_EQ(scans_[0].points->at(0).return_type, static_cast<uint8_t>(ReturnType::FIRST));
  EXPECT_EQ(scans_[0].points->at(192).return_type, static_cast<uint8_t>(ReturnType::SECOND));
  EXPECT_NEAR(scans_[0].points->at(0).distance, 12.0, 1e-3);
  EXPECT_NEAR(scans_[0].points->at(192).distance, 16.0, 1e-3);
  // identical firing offsets for both echoes (same column)
  EXPECT_EQ(scans_[0].points->at(0).time_stamp, scans_[0].points->at(192).time_stamp);
}

TEST_F(Vanjee760DecoderTest, SingleReturnModeKeepsFirstEchoOnly)
{
  auto decoder = make_decoder(
    vanjee_test::make_config(SensorModel::VANJEE_760, ReturnMode::FIRST));

  auto spec = vanjee_test::HeaderSpec{};
  spec.lidar_type = 0x0201;
  spec.total_pkt_num = 2;
  spec.echo_num = 2;

  spec.pkt_id = 1;
  auto p1 = vanjee_test::make_760_v1_1_packet(spec, [](uint16_t) {
    return std::make_tuple<uint16_t, uint8_t, uint8_t>(3000, 10, 0);
  });
  spec.pkt_id = 2;
  auto p2 = vanjee_test::make_760_v1_1_packet(spec, [](uint16_t) {
    return std::make_tuple<uint16_t, uint8_t, uint8_t>(4000, 20, 0);
  });
  ASSERT_TRUE(decoder->unpack(p1, 0).metadata_or_error.has_value());
  ASSERT_TRUE(decoder->unpack(p2, 0).metadata_or_error.has_value());

  ASSERT_EQ(scans_.size(), 1u);
  EXPECT_EQ(scans_[0].points->size(), 192u);  // second echo dropped
}

TEST_F(Vanjee760DecoderTest, HostTimeUsedWhenSensorTimeDisabled)
{
  auto decoder = make_decoder(
    vanjee_test::make_config(SensorModel::VANJEE_760, ReturnMode::DUAL, false));

  auto spec = vanjee_test::HeaderSpec{};
  spec.lidar_type = 0x0201;
  spec.total_pkt_num = 1;
  spec.timestamp_s = 0u;  // sensor timestamp would be wrong on purpose
  spec.timestamp_ns = 0u;

  const auto packet = vanjee_test::make_760_v1_1_packet(spec, [](uint16_t) {
    return std::make_tuple<uint16_t, uint8_t, uint8_t>(3000, 10, 0);
  });
  // receive time = 1750000123.456789 s expressed in ns
  ASSERT_TRUE(
    decoder->unpack(packet, 1'750'000'123'456'789'000ULL).metadata_or_error.has_value());
  ASSERT_EQ(scans_.size(), 1u);
  EXPECT_NEAR(scans_[0].timestamp_s, 1'750'000'123.456789, 1e-6);
}

TEST_F(Vanjee760DecoderTest, DifopAndGarbageRejected)
{
  auto decoder = make_decoder(vanjee_test::make_config(SensorModel::VANJEE_760));

  std::vector<uint8_t> difop(34, 0);
  difop[0] = 0xFF;
  difop[1] = 0xAA;
  auto result = decoder->unpack(difop, 0);
  ASSERT_FALSE(result.metadata_or_error.has_value());
  EXPECT_EQ(result.metadata_or_error.error(), VanjeeDecodeError::NOT_MSOP);

  const std::vector<uint8_t> garbage{0x01, 0x02, 0x03};
  result = decoder->unpack(garbage, 0);
  ASSERT_FALSE(result.metadata_or_error.has_value());

  // valid magic but corrupted tail
  auto spec = vanjee_test::HeaderSpec{};
  spec.lidar_type = 0x0201;
  auto packet = vanjee_test::make_760_v1_1_packet(spec, [](uint16_t) {
    return std::make_tuple<uint16_t, uint8_t, uint8_t>(3000, 10, 0);
  });
  packet[packet.size() - 2] = 0x00;
  result = decoder->unpack(packet, 0);
  ASSERT_FALSE(result.metadata_or_error.has_value());
  EXPECT_EQ(result.metadata_or_error.error(), VanjeeDecodeError::PACKET_PARSE_FAILED);
}

}  // namespace
