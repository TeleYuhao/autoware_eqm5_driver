#pragma once
// eqm5_ars408 → autoware_sensing_msgs/RadarObjects 字段换算：纯函数、无 ROS
// 依赖（selftest.sh 直测）。rms 档位物理量换算取自大陆官方 ars_40X
// object_list.hpp 的 signal_value_table（见 README「上车待确认」）。
#include <array>
#include <cstdint>

namespace eqm5_ars408
{

// ---- 输入：与 Ars408Decoder 解码字段一一对应（原厂命名：纵向/横向）----
struct RadarTargetIn
{
  std::uint32_t id = 0;
  double lon = 0.0;    // 纵向距离 m
  double lat = 0.0;    // 横向距离 m
  double vlon = 0.0;   // 纵向相对速度 m/s
  double vlat = 0.0;   // 横向相对速度 m/s
  double alon = 0.0;   // 纵向相对加速度 m/s²
  double alat = 0.0;   // 横向相对加速度 m/s²
  double length = 0.0; // m
  double width = 0.0;  // m
  double ori_deg = 0.0;      // 朝向角 deg
  std::uint8_t cls = 0;      // obstacle_class 0..7
  std::uint8_t dyn_prop = 0; // 动态特性 0..7
  std::uint8_t meas_state = 0;
  std::uint8_t prob_of_exist = 0; // 0..7
  std::uint8_t rms_dlong = 0, rms_dlat = 0;
  std::uint8_t rms_vlong = 0, rms_vlat = 0;
  std::uint8_t rms_along = 0, rms_alat = 0;
  std::uint8_t rms_ori = 0;
};

// ---- 输出：autoware_sensing_msgs/RadarObject 净荷（ROS x 前 y 左，REP-103）----
struct RadarTargetOut
{
  std::uint32_t object_id = 0;
  double x = 0.0, y = 0.0;      // 位置（雷达系）
  double vx = 0.0, vy = 0.0;    // 相对速度（绝对速度换算由下游 converter 做）
  double ax = 0.0, ay = 0.0;
  double size_x = 0.0, size_y = 0.0;
  double var_x = 0.0, var_y = 0.0;  // 位置方差（rms²，对角）
  double var_vx = 0.0, var_vy = 0.0;
  double var_ax = 0.0, var_ay = 0.0;
  double orientation = 0.0;      // rad
  double orientation_std = 0.0;  // rad
  double existence_probability = 0.0;
  std::uint8_t measurement_status = 0;
  std::uint8_t movement_status = 0;
  std::uint8_t classification_label = 0;  // RadarClassification label
};

// ARS408 rms 档位索引(0..30) -> 物理量（单位随字段：m / m/s / m/s² / deg）。
// 官方 signal_value_table 原表 31 档；索引 31 官方表本身越界，按 30 截断。
inline double rms_to_std(std::uint8_t idx)
{
  static constexpr std::array<double, 31> kTable{
    0.005, 0.006, 0.008, 0.011, 0.014, 0.018, 0.023, 0.029,
    0.038, 0.049, 0.063, 0.081, 0.105, 0.135, 0.174, 0.224,
    0.288, 0.371, 0.478, 0.616, 0.794, 1.023, 1.317, 1.697,
    2.187, 2.817, 3.630, 4.676, 6.025, 7.762, 10.000};
  static_assert(kTable.size() == 31, "official table has 31 entries");
  return kTable[idx < 30 ? idx : 30];
}

// RadarClassification label（autoware_sensing_msgs）：
// UNKNOWN=0 CAR=1 TRUCK=2 BUS=3 TRAILER=4 MOTORCYCLE=5 BICYCLE=6 PEDESTRIAN=7
// ARS408 obstacle_class：0未知 1车 2卡车 3人 4摩托 5自行车 6宽 7保留
inline std::uint8_t class_to_label(std::uint8_t c)
{
  switch (c) {
    case 1: return 1;  // CAR
    case 2: return 2;  // TRUCK
    case 3: return 7;  // PEDESTRIAN
    case 4: return 5;  // MOTORCYCLE
    case 5: return 6;  // BICYCLE
    default: return 0; // UNKNOWN（0 未知 / 6 宽 / 7 保留）
  }
}

// RadarObject movement_status：INVALID=0 DYNAMIC=1 STATIC=2 UNKNOWN=3
// ARS408 dyn_prop：0运动 1静止 2来向 3静止候选 4未知 5横穿静止 6横穿运动 7运动后停止
inline std::uint8_t dynprop_to_movement(std::uint8_t d)
{
  switch (d) {
    case 0: case 2: case 6: return 1;          // DYNAMIC
    case 1: case 3: case 5: case 7: return 2;  // STATIC（7 停止按静态处理）
    default: return 3;                         // UNKNOWN
  }
}

// RadarObject measurement_status：INVALID=0 MEASURED=1 PREDICTED=2 NEW=3 UNKNOWN=4
// ARS408 meas_state：0已删除 1新建 2已测量 3预测 4合并删除 5合并新建
inline std::uint8_t measstate_to_status(std::uint8_t m)
{
  switch (m) {
    case 1: case 5: return 3;  // NEW
    case 2: return 1;          // MEASURED
    case 3: return 2;          // PREDICTED
    case 0: case 4: return 0;  // INVALID（已删除）
    default: return 4;
  }
}

// prob_of_exist 0..7 档 -> [0,1]（取档中值近似；0=无效）
inline double prob_to_existence(std::uint8_t p)
{
  static constexpr std::array<double, 8> kProb{0.0, 0.125, 0.375, 0.625, 0.825, 0.945, 0.995, 1.0};
  return kProb[p < 8 ? p : 7];
}

inline constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;

// 完整换算（轴向交换：原厂纵向/横向 -> ROS x 前 / y 左）
inline RadarTargetOut convert_radar_target(const RadarTargetIn & in)
{
  RadarTargetOut o;
  o.object_id = in.id;
  o.x = in.lon;
  o.y = in.lat;
  o.vx = in.vlon;
  o.vy = in.vlat;
  o.ax = in.alon;
  o.ay = in.alat;
  o.size_x = in.length;
  o.size_y = in.width;
  o.var_x = rms_to_std(in.rms_dlong) * rms_to_std(in.rms_dlong);
  o.var_y = rms_to_std(in.rms_dlat) * rms_to_std(in.rms_dlat);
  o.var_vx = rms_to_std(in.rms_vlong) * rms_to_std(in.rms_vlong);
  o.var_vy = rms_to_std(in.rms_vlat) * rms_to_std(in.rms_vlat);
  o.var_ax = rms_to_std(in.rms_along) * rms_to_std(in.rms_along);
  o.var_ay = rms_to_std(in.rms_alat) * rms_to_std(in.rms_alat);
  o.orientation = in.ori_deg * kDeg2Rad;  // RadarObject.orientation 按 rad 填（单位待上车确认）
  o.orientation_std = rms_to_std(in.rms_ori) * kDeg2Rad;
  o.existence_probability = prob_to_existence(in.prob_of_exist);
  o.measurement_status = measstate_to_status(in.meas_state);
  o.movement_status = dynprop_to_movement(in.dyn_prop);
  o.classification_label = class_to_label(in.cls);
  return o;
}

}  // namespace eqm5_ars408
