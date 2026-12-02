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
// Numerical cross-check of the Nebula 750 decoder against the VENDOR
// formulas transcribed from the 750 SDK open decoder
// (wlr750/decoder/decoder_vanjee_750.hpp:604-646 angle callback and
// decoder_packet_general_version_base.hpp:426-474 getPoint), plus the CSV
// calibration loader against the shipped vendor tables.

#include "packet_builder.hpp"

#include <vanjee_decoders/vanjee_decoder_750.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <iterator>
#include <memory>

namespace
{

using namespace nebula::drivers;

/// Synthetic table: 45x45 (active 5x5 after the 20-entry margin).
VanjeeCalibrationConfiguration make_synthetic_calibration()
{
  VanjeeCalibrationConfiguration calibration;
  calibration.azimuth_deg.resize(45);
  calibration.elevation_deg.resize(45);
  for (size_t r = 0; r < 45; ++r) {
    calibration.azimuth_deg[r].resize(45);
    calibration.elevation_deg[r].resize(45);
    for (size_t c = 0; c < 45; ++c) {
      calibration.azimuth_deg[r][c] = 0.5F * static_cast<float>(c) - 10.0F;
      calibration.elevation_deg[r][c] =
        -30.0F + 0.25F * static_cast<float>(r) + 0.01F * static_cast<float>(c);
    }
  }
  return calibration;
}

/// Vendor reference computation for one 750 point (transcribed).
struct VendorReference750
{
  static void compute(
    const VanjeeCalibrationConfiguration & calibration,
    const vanjee_packet::PacketHeader & h, int32_t col_index, uint16_t channel,
    uint16_t raw_distance, double & x, double & y, double & z, double & azimuth_mdeg,
    double & elevation_mdeg, double & distance_m, uint32_t & time_offset_ns)
  {
    // vendor: row/col offsets clamped to +/-20 (decoder_vanjee_750.hpp:604-619)
    int row_offset = h.row_offset;
    int col_offset = h.col_offset;
    if (row_offset > 20) row_offset = 20;
    if (row_offset < -20) row_offset = -20;
    if (col_offset > 20) col_offset = 20;
    if (col_offset < -20) col_offset = -20;

    const int table_row = channel + row_offset + 20;
    const int table_col = col_index + col_offset + 20;

    // vendor line 636: (int32_t)(HA*1000 + 270000) % 360000
    const int32_t hor_angle = static_cast<int32_t>(
      calibration.azimuth_deg[table_row][table_col] * 1000.0F + 270000.0F) %
      360000;
    // vendor line 640 + getPoint :430
    const uint32_t elevation = static_cast<uint32_t>(
      calibration.elevation_deg[table_row][table_col] * 1e3F + 360000.0F) %
      360000;

    const double distance = raw_distance * h.distance_resolution_mm * 1e-3;
    // vendor getPoint :456-459
    const double dxy = distance * cos_mdeg(elevation);
    x = dxy * cos_mdeg(hor_angle);
    y = dxy * sin_mdeg(hor_angle);
    z = distance * sin_mdeg(elevation);

    azimuth_mdeg = hor_angle;
    elevation_mdeg = elevation;
    distance_m = distance;

    // vendor initLdLuminousMoment :279-294
    const double frequency_hz = static_cast<uint16_t>(h.operate_frequency * 0.01);
    const double offset = 1.0 / frequency_hz / (h.col_channel_num / 4);
    const double moment = (col_index / 4) * offset;
    time_offset_ns = static_cast<uint32_t>(moment * 1e9);
  }

  static double cos_mdeg(int64_t mdeg)
  {
    return std::cos(mdeg * 1e-3 * M_PI / 180.0);
  }
  static double sin_mdeg(int64_t mdeg)
  {
    return std::sin(mdeg * 1e-3 * M_PI / 180.0);
  }
};

class Vanjee750DecoderTest : public ::testing::Test
{
protected:
  struct CapturedScan
  {
    NebulaPointCloudPtr points;
    double timestamp_s;
  };

  std::vector<CapturedScan> scans_;

  std::shared_ptr<Vanjee750Decoder> make_decoder(
    VanjeeSensorConfiguration config, VanjeeCalibrationConfiguration calibration)
  {
    auto decoder = std::make_shared<Vanjee750Decoder>(
      std::make_shared<VanjeeSensorConfiguration>(config),
      std::make_shared<VanjeeCalibrationConfiguration>(std::move(calibration)));
    decoder->set_pointcloud_callback(
      [this](const NebulaPointCloudPtr & points, double timestamp_s) {
        scans_.push_back(CapturedScan{points, timestamp_s});
      });
    return decoder;
  }

  vanjee_test::HeaderSpec base_750_spec()
  {
    vanjee_test::HeaderSpec spec{};
    spec.lidar_type = 0x0101;
    spec.total_pkt_num = 5;
    spec.pkt_id = 2;
    spec.col_channel_num = 5;    // frame columns (active)
    spec.row_channel_num = 5;    // frame lines (active)
    spec.row_channel_num_in_data_block = 5;
    spec.col_channel_num_in_data_block = 1;
    spec.distance_resolution_mm = 4;
    spec.row_offset = 3;
    spec.col_offset = -2;
    spec.operate_frequency = 1000;  // 10 Hz
    return spec;
  }
};

TEST_F(Vanjee750DecoderTest, MatchesVendorFormulasWithOffsets)
{
  auto decoder = make_decoder(
    vanjee_test::make_config(SensorModel::VANJEE_750), make_synthetic_calibration());

  auto spec = base_750_spec();
  spec.total_pkt_num = spec.pkt_id;  // close the scan with this packet
  const auto packet = vanjee_test::make_750_packet(spec, [](uint16_t unit) {
    return std::make_tuple(static_cast<uint16_t>(2000 + unit * 111), static_cast<uint8_t>(unit * 13));
  });

  ASSERT_TRUE(decoder->unpack(packet, 0).metadata_or_error.has_value());
  ASSERT_EQ(scans_[0].points->size(), 5u);

  const auto header = vanjee_packet::parse_header(packet.data());
  const int32_t col_index = spec.pkt_id - 1;  // (pkt_id-1)*1/1

  const auto & points = *scans_[0].points;
  for (uint16_t unit = 0; unit < 5; ++unit) {
    double x = 0, y = 0, z = 0, az = 0, el = 0, dist = 0;
    uint32_t t_off = 0;
    VendorReference750::compute(
      make_synthetic_calibration(), header, col_index, unit, 2000 + unit * 111, x, y, z, az,
      el, dist, t_off);

    EXPECT_NEAR(points[unit].x, x, 1e-3) << "unit " << unit;
    EXPECT_NEAR(points[unit].y, y, 1e-3) << "unit " << unit;
    EXPECT_NEAR(points[unit].z, z, 1e-3) << "unit " << unit;
    EXPECT_NEAR(points[unit].distance, dist, 1e-4) << "unit " << unit;
    EXPECT_NEAR(points[unit].azimuth, az * 1e-3 * M_PI / 180.0, 1e-5) << "unit " << unit;
    EXPECT_NEAR(points[unit].elevation, el * 1e-3 * M_PI / 180.0, 1e-5) << "unit " << unit;
    EXPECT_EQ(points[unit].intensity, unit * 13) << "unit " << unit;
    EXPECT_EQ(points[unit].channel, unit + 1) << "unit " << unit;  // 1-based ring
    EXPECT_EQ(points[unit].time_stamp, t_off) << "unit " << unit;
  }

  // 10 Hz frame, 5 columns -> 1 group (5/4 = 1): group period 0.1 s
  // col_index 1 -> 1/4 = 0 -> offset 0
  EXPECT_EQ(points[0].time_stamp, 0u);
}

TEST_F(Vanjee750DecoderTest, MissingCalibrationIsFatal)
{
  auto decoder =
    std::make_shared<Vanjee750Decoder>(std::make_shared<VanjeeSensorConfiguration>(
                                         vanjee_test::make_config(SensorModel::VANJEE_750)),
                                       nullptr);

  const auto packet = vanjee_test::make_750_packet(base_750_spec(), [](uint16_t) {
    return std::make_tuple<uint16_t, uint8_t>(2000, 5);
  });
  const auto result = decoder->unpack(packet, 0);
  ASSERT_FALSE(result.metadata_or_error.has_value());
  EXPECT_EQ(result.metadata_or_error.error(), VanjeeDecodeError::CALIBRATION_MISSING);
}

TEST_F(Vanjee750DecoderTest, LoadsShippedVendorTables)
{
  // VANJEE_DECODERS_SOURCE_DIR is defined by CMake for this test.
  const std::string base =
#ifdef VANJEE_DECODERS_SOURCE_DIR
    std::string(VANJEE_DECODERS_SOURCE_DIR) + "/calibration";
#else
    std::string("calibration");
#endif

  const auto calibration = VanjeeCalibrationConfiguration::from_files(
    base + "/Vanjee_750E_HA.csv", base + "/Vanjee_750E_VA.csv");
  ASSERT_TRUE(calibration.has_value()) << calibration.error();
  EXPECT_EQ(calibration.value().rows(), 190u);
  EXPECT_EQ(calibration.value().cols(), 340u);

  // Spot-check against the head of the vendor files:
  // VA row 1 starts -28.2199, HA row 1 starts 15.7303 (see VENDOR_DRIVER_ANALYSIS.md)
  EXPECT_NEAR(calibration.value().elevation_deg[0][0], -28.2199F, 1e-4F);
  EXPECT_NEAR(calibration.value().azimuth_deg[0][0], 15.7303F, 1e-4F);

  // margin semantics: active entry (row 0, col 0) sits at [20][20]
  const float va_active = calibration.value().elevation_deg[20][20];
  const float ha_active = calibration.value().azimuth_deg[20][20];
  EXPECT_TRUE(va_active != calibration.value().elevation_deg[0][0]);
  EXPECT_TRUE(ha_active != calibration.value().azimuth_deg[0][0]);
}

TEST_F(Vanjee750DecoderTest, ScanCompletionAndEchoSelection)
{
  auto decoder = make_decoder(
    vanjee_test::make_config(SensorModel::VANJEE_750, ReturnMode::DUAL),
    make_synthetic_calibration());

  auto spec = base_750_spec();
  spec.total_pkt_num = 4;
  spec.echo_num = 2;
  spec.row_offset = 0;
  spec.col_offset = 0;

  // 4 packets: (pkt1,e1) (pkt2,e2) (pkt3,e1) (pkt4=eof,e2)
  for (uint16_t pkt = 1; pkt <= 4; ++pkt) {
    spec.pkt_id = pkt;
    const auto packet = vanjee_test::make_750_packet(spec, [pkt](uint16_t unit) {
      return std::make_tuple(static_cast<uint16_t>(1000 + 100 * pkt + unit), 7);
    });
    const auto result = decoder->unpack(packet, 0);
    ASSERT_TRUE(result.metadata_or_error.has_value());
    EXPECT_EQ(result.metadata_or_error.value().did_scan_complete, pkt == 4);
  }

  // col indexes: pkt1->0(e1) pkt2->0(e2) pkt3->1(e1) pkt4->1(e2) => 4x5 points
  ASSERT_EQ(scans_.size(), 1u);
  EXPECT_EQ(scans_[0].points->size(), 20u);
}

TEST_F(Vanjee750DecoderTest, DistanceZeroAndOutOfRangeDropped)
{
  // max_range 20 m: raw 10000 * 4 mm = 40 m is out of range
  auto decoder = make_decoder(
    vanjee_test::make_config(SensorModel::VANJEE_750, ReturnMode::DUAL, true, 0.0, 20.0),
    make_synthetic_calibration());

  auto spec = base_750_spec();
  spec.total_pkt_num = spec.pkt_id;  // close the scan with this packet
  const auto packet = vanjee_test::make_750_packet(spec, [](uint16_t unit) {
    if (unit == 1) return std::make_tuple<uint16_t, uint8_t>(0, 0);       // no return
    if (unit == 2) return std::make_tuple<uint16_t, uint8_t>(10000, 5);   // 40 m, out of range
    return std::make_tuple<uint16_t, uint8_t>(2500, 9);                   // 10 m, kept
  });
  ASSERT_TRUE(decoder->unpack(packet, 0).metadata_or_error.has_value());
  EXPECT_EQ(scans_[0].points->size(), 3u);
}

TEST_F(Vanjee750DecoderTest, RealCapturedMsopPacketDecodes)
{
  // Regression: a 739-byte MSOP packet captured from the deployed 750E
  // (left unit, protocol 0x0102, 300 cols x 150 lines, 1 mm distance LSB).
  // Its info_flag requests BCC (bits 6-7 = 3) with the check value stored in
  // check_[1] (size-3) and check_[0] (size-4) zeroed. The pre-fix validator
  // compared check_[0] and dropped this packet — ~99.6% of the stream —
  // shredding every frame into ~150-point slivers (no recognizable shape).
#ifdef NEBULA_VANJEE_SOURCE_DIR
  const std::string fixture =
    std::string(NEBULA_VANJEE_SOURCE_DIR) + "/tests/fixtures/vanjee_750e_real_msop.bin";
#else
  const std::string fixture("tests/fixtures/vanjee_750e_real_msop.bin");
#endif
  std::ifstream in(fixture, std::ios::binary);
  ASSERT_TRUE(in.good()) << fixture;
  const std::vector<uint8_t> packet(
    (std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  ASSERT_EQ(packet.size(), 739u);

  EXPECT_EQ(
    vanjee_packet::classify(packet.data(), packet.size()),
    vanjee_packet::PacketKind::MSOP_750);
  // The pre-fix validator rejected exactly this packet.
  EXPECT_TRUE(vanjee_packet::validate_tail_and_checksum(packet.data(), packet.size()));

  const auto header = vanjee_packet::parse_header(packet.data());
  EXPECT_EQ(header.protocol_version, 0x0102);
  EXPECT_EQ(header.lidar_type, 0x0101);
  EXPECT_EQ(header.circle_id, 59592u);
  EXPECT_EQ(header.total_pkt_num, 300u);
  EXPECT_EQ(header.pkt_id, 62u);
  EXPECT_EQ(header.echo_num, 1u);
  EXPECT_EQ(header.col_channel_num, 300u);
  EXPECT_EQ(header.row_channel_num, 150u);
  EXPECT_EQ(header.data_block_packet_type, 1u);
  EXPECT_EQ(header.data_block_num_in_packet, 1u);
  EXPECT_EQ(header.valid_data_block_num_in_packet, 1u);
  EXPECT_EQ(header.row_channel_num_in_data_block, 150u);
  EXPECT_EQ(header.col_channel_num_in_data_block, 1u);
  EXPECT_EQ(header.distance_resolution_mm, 1u);
  EXPECT_EQ(header.row_offset, -1);
  EXPECT_EQ(header.col_offset, 0);

  // Decode with the real 750E tables; force a scan close by patching pkt_id
  // to total_pkt_num (the BCC covers the header, so re-stamp it afterwards).
  const auto calibration = VanjeeCalibrationConfiguration::from_files(
    std::string(VANJEE_DECODERS_SOURCE_DIR) + "/calibration/Vanjee_750E_HA.csv",
    std::string(VANJEE_DECODERS_SOURCE_DIR) + "/calibration/Vanjee_750E_VA.csv");
  ASSERT_TRUE(calibration.has_value()) << calibration.error();
  auto decoder = make_decoder(
    vanjee_test::make_config(SensorModel::VANJEE_750), calibration.value());

  auto closing = packet;
  vanjee_test::put_le16(closing, 12, header.total_pkt_num);  // pkt_id = 300
  closing[closing.size() - 3] =
    vanjee_packet::check_bcc(closing.data(), 2, closing.size() - 4);

  const auto result = decoder->unpack(closing, 0);
  ASSERT_TRUE(result.metadata_or_error.has_value());
  ASSERT_EQ(scans_.size(), 1u);

  // Every non-zero return of the single 150-unit column becomes a point
  // (units start at header + 5: start_flag + reserved[4]).
  uint16_t nonzero_units = 0;
  for (uint16_t unit = 0; unit < VANJEE_750_MAX_UNITS_PER_BLOCK; ++unit) {
    if (vanjee_packet::le16(closing.data() + 66 + 5 + unit * 4) != 0) ++nonzero_units;
  }
  const auto & points = *scans_[0].points;
  EXPECT_EQ(points.size(), nonzero_units);
  for (const auto & point : points) {
    EXPECT_GE(point.channel, 1u);
    EXPECT_LE(point.channel, 150u);
    EXPECT_GT(point.distance, 0.0F);
    EXPECT_LT(point.distance, 30.0F);
  }
  // One column, col_index = 299: luminous group 299/4 = 74, group period
  // (uint32)(1/10 Hz/(300/4) * 1e9) = 1'333'333 ns -> 74 * 1'333'333.
  EXPECT_EQ(points[0].time_stamp, 74u * 1'333'333u);
}

TEST_F(Vanjee750DecoderTest, SensorTimeOffsetShiftsScanStamp)
{
  // 票 07 B5:use_sensor_time=true 且 timestamp_offset_sec=-37.0(750E 包内
  // TAI→UTC 换算)时,帧时戳 = 包内时戳 − 3.7e10 ns;换算只发生在
  // select_timestamp() 单点。
  auto config = vanjee_test::make_config(SensorModel::VANJEE_750);
  config.timestamp_offset_sec = -37.0;
  auto decoder = make_decoder(config, make_synthetic_calibration());

  auto spec = base_750_spec();
  spec.total_pkt_num = spec.pkt_id;  // close the scan with this packet
  spec.clock_source = 3;             // PTP(票 07 B4 判据枚举)
  const auto packet = vanjee_test::make_750_packet(spec, [](uint16_t) {
    return std::make_tuple<uint16_t, uint8_t>(2000, 5);
  });

  const auto header = vanjee_packet::parse_header(packet.data());
  const auto result = decoder->unpack(packet, 0);
  ASSERT_TRUE(result.metadata_or_error.has_value());
  // 票 07 B4:metadata 带出 clock_source,供 wrapper 失锁告警消费。
  EXPECT_EQ(result.metadata_or_error.value().clock_source, 3u);
  ASSERT_EQ(scans_.size(), 1u);

  // 包内 1.7e18 ns 量级,uint64→double 舍入 ~百 ns 级,1e-6 s 容差覆盖之;
  // 漏做换算(37 s)或符号反(74 s)都远超容差。
  const uint64_t expected_ns = header.timestamp_ns - static_cast<uint64_t>(37.0 * 1e9);
  EXPECT_NEAR(scans_[0].timestamp_s, static_cast<double>(expected_ns) * 1e-9, 1e-6);
}

TEST_F(Vanjee750DecoderTest, HostReceiveTimeIgnoresOffset)
{
  // 票 07 B5:use_sensor_time=false 仍取收包时戳(现状回归锚)——false 分支
  // 一字未动,timestamp_offset_sec 不参与。
  auto config = vanjee_test::make_config(SensorModel::VANJEE_750, ReturnMode::DUAL, false);
  config.timestamp_offset_sec = -37.0;  // 即使误配也不得影响 false 分支
  auto decoder = make_decoder(config, make_synthetic_calibration());

  auto spec = base_750_spec();
  spec.total_pkt_num = spec.pkt_id;
  const auto packet = vanjee_test::make_750_packet(spec, [](uint16_t) {
    return std::make_tuple<uint16_t, uint8_t>(2000, 5);
  });

  const uint64_t receive_time_ns = 1'234'567'890'123ULL;
  ASSERT_TRUE(decoder->unpack(packet, receive_time_ns).metadata_or_error.has_value());
  ASSERT_EQ(scans_.size(), 1u);
  EXPECT_NEAR(scans_[0].timestamp_s, static_cast<double>(receive_time_ns) * 1e-9, 1e-6);
}

}  // namespace
