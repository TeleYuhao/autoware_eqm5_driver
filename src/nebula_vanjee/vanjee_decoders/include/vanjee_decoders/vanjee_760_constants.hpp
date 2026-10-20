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
// Fixed characteristics of the Vanjee 760 (192-line mechanical LiDAR),
// transcribed from the vendor 760 SDK:
// driver/vanjee_lidar_760_sdk/src/vanjee_driver/src/vanjee_driver/driver/
// decoder/wlr760/decoder/decoder_vanjee_760.hpp
//   - ver_angle_type1_: lines 227-238 (vertical angle table, 0.001 deg)
//   - luminous_period_of_ld_ = 8.33333e-5 s: line 217
//   - getTimeSequenceOffsetHorAngle: lines 373-385
//
// NOTE: the older 750 SDK carries a DIFFERENT table (±12500 mdeg, step ~131,
// decoder_vanjee_760.hpp:147-158 of the 750 SDK) and a different LD period
// (9.25e-5 s). The 760 SDK is the one deployed on the vehicle; its values are
// used here. See docs/vanjee/PROTOCOL_DIFF_750_760.md.

#ifndef VANJEE_DECODERS__VANJEE_760_CONSTANTS_HPP_
#define VANJEE_DECODERS__VANJEE_760_CONSTANTS_HPP_

#include <array>
#include <cstddef>
#include <cstdint>

namespace nebula::drivers::vanjee_760
{

inline constexpr size_t k_channels = 192;
/// LD luminous period per column [s] (760 SDK, line 217).
inline constexpr double k_luminous_period_of_ld_s = 8.33333e-5;
/// Frame columns of the 120° and 140° FOV modes.
inline constexpr uint16_t k_columns_120deg = 800;
inline constexpr uint16_t k_columns_140deg = 936;
/// 760 hard distance limits [m] (vendor getConstParam).
inline constexpr float k_min_range = 1.5F;
inline constexpr float k_max_range = 260.0F;
/// Nominal distance resolution [m] (vendor DISTANCE_RES).
inline constexpr float k_distance_resolution = 0.004F;
/// Nominal horizontal resolution [0.01 deg] and max azimuth [0.01 deg]
/// (vendor members hor_resolution_ / max_hor_angle_).
inline constexpr uint16_t k_default_hor_resolution_cdeg = 15;

/// Vertical angle table, 0.001 deg, channel 0..191 (760 SDK lines 227-238,
/// transcribed verbatim).
inline const std::array<int32_t, k_channels> k_vertical_angles_mdeg = {
  12471,  12333,  12195,  12058,  11920,  11783,  11646,  11509,  11373,  11237,
  11100,  10965,  10829,  10694,  10558,  10423,  10288,  10154,  10019,  9885,
  9751,   9617,   9483,   9350,   9217,   9083,   8950,   8818,   8685,   8553,
  8420,   8288,   8156,   8024,   7893,   7761,   7630,   7499,   7368,   7237,
  7106,   6975,   6845,   6715,   6584,   6454,   6324,   6195,   6065,   5935,
  5806,   5677,   5547,   5418,   5289,   5160,   5032,   4903,   4774,   4646,
  4518,   4389,   4261,   4133,   4005,   3877,   3749,   3621,   3494,   3366,
  3238,   3111,   2983,   2856,   2729,   2601,   2474,   2347,   2220,   2093,
  1966,   1839,   1712,   1585,   1458,   1331,   1204,   1077,   951,    824,
  697,    570,    444,    317,    190,    63,     -63,    -190,   -317,   -444,
  -570,   -697,   -824,   -951,   -1077,  -1204,  -1331,  -1458,  -1585,  -1712,
  -1839,  -1966,  -2093,  -2220,  -2347,  -2474,  -2601,  -2729,  -2856,  -2983,
  -3111,  -3238,  -3366,  -3494,  -3621,  -3749,  -3877,  -4005,  -4133,  -4261,
  -4389,  -4518,  -4646,  -4774,  -4903,  -5032,  -5160,  -5289,  -5418,  -5547,
  -5677,  -5806,  -5935,  -6065,  -6195,  -6324,  -6454,  -6584,  -6715,  -6845,
  -6975,  -7106,  -7237,  -7368,  -7499,  -7630,  -7761,  -7893,  -8024,  -8156,
  -8288,  -8420,  -8553,  -8685,  -8818,  -8950,  -9083,  -9217,  -9350,  -9483,
  -9617,  -9751,  -9885,  -10019, -10154, -10288, -10423, -10558, -10694, -10829,
  -10965, -11100, -11237, -11373, -11509, -11646, -11783, -11920, -12058, -12195,
  -12331, -12471};

/// @brief Azimuth compensation [0.001 deg] for the 192-LD time-sequential
/// firing, transcribed from the vendor (760 SDK lines 373-385; identical in
/// the 750 SDK open decoder lines 342-352).
/// @param speed rpm_raw / 100.0 (as computed by the vendor)
/// @param line 1-based line id
inline int32_t time_sequence_offset_hor_angle(float speed, int line)
{
  int32_t h_offset = 0;
  if ((line >= 25 && line <= 48) || (line >= 169 && line <= 192)) {
    h_offset = static_cast<int32_t>(speed * 126 * 1e-3);
  } else if ((line >= 73 && line <= 96) || (line >= 121 && line <= 144)) {
    h_offset = static_cast<int32_t>(speed * 252 * 1e-3);
  } else if ((line >= 49 && line <= 72) || (line >= 97 && line <= 120)) {
    h_offset = static_cast<int32_t>(speed * 216 * 1e-3);
  } else if ((line >= 1 && line <= 24) || (line >= 145 && line <= 168)) {
    h_offset = static_cast<int32_t>(speed * 342 * 1e-3);
  }
  return h_offset;
}

/// @brief Per-point firing offset [ns] relative to the scan start, following
/// the vendor luminous-moment table
/// (760 SDK initLdLuminousMoment, lines 283-301):
///   moment[col][row] = col * period + row * (period / 192)
inline uint64_t point_time_offset_ns(uint32_t col, uint32_t row)
{
  const double moment_s =
    col * k_luminous_period_of_ld_s + row * (k_luminous_period_of_ld_s / 192.0);
  return static_cast<uint64_t>(moment_s * 1e9);
}

}  // namespace nebula::drivers::vanjee_760

#endif  // VANJEE_DECODERS__VANJEE_760_CONSTANTS_HPP_
