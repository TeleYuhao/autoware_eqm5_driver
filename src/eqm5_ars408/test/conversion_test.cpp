// radar_objects_conversion.hpp 单测（g++ 直编，无 ROS 依赖；selftest.sh 调用）。
// 核心：轴向交换 —— 正前方目标（纵向=距离、横向≈0）必须输出 ROS x≈距离、y≈0。
// 注意：与原厂 Sensorradar 的 y=纵向/x=横向 相反，此处是 ROS REP-103 表达。
#include <cassert>
#include <cmath>
#include <cstdio>

#include "eqm5_ars408/radar_objects_conversion.hpp"

using namespace eqm5_ars408;

int main()
{
  // ---- 轴向交换：正前方目标 ----
  RadarTargetIn ahead;
  ahead.id = 7;
  ahead.lon = 42.0;   // 正前方 42m
  ahead.lat = 0.0;    // 无横向偏移
  ahead.vlon = -5.0;  // 接近中 5m/s
  RadarTargetOut o = convert_radar_target(ahead);
  assert(std::fabs(o.x - 42.0) < 1e-9);  // 距离落在 x（前）
  assert(std::fabs(o.y) < 1e-9);         // y（左）≈0
  assert(std::fabs(o.vx - (-5.0)) < 1e-9);

  // 侧向目标：横向值不丢、不镜像（符号方向上车再确认）
  RadarTargetIn side = ahead;
  side.lat = 3.5;
  o = convert_radar_target(side);
  assert(std::fabs(o.x - 42.0) < 1e-9);
  assert(std::fabs(o.y - 3.5) < 1e-9);

  // ---- rms 官方表 ----
  assert(std::fabs(rms_to_std(0) - 0.005) < 1e-12);
  assert(std::fabs(rms_to_std(4) - 0.014) < 1e-12);
  assert(std::fabs(rms_to_std(30) - 10.0) < 1e-12);
  assert(std::fabs(rms_to_std(31) - 10.0) < 1e-12);  // 越界截断

  // 方差 = rms²（对角）
  RadarTargetIn rms_in;
  rms_in.rms_dlong = 30;  // 10m
  o = convert_radar_target(rms_in);
  assert(std::fabs(o.var_x - 100.0) < 1e-9);

  // ---- 枚举映射 ----
  assert(class_to_label(1) == 1);   // 车 -> CAR
  assert(class_to_label(3) == 7);   // 人 -> PEDESTRIAN
  assert(class_to_label(6) == 0);   // 宽 -> UNKNOWN
  assert(dynprop_to_movement(0) == 1);  // 运动 -> DYNAMIC
  assert(dynprop_to_movement(1) == 2);  // 静止 -> STATIC
  assert(dynprop_to_movement(4) == 3);  // 未知 -> UNKNOWN
  assert(dynprop_to_movement(7) == 2);  // 运动后停止 -> STATIC
  assert(measstate_to_status(2) == 1);  // 已测量 -> MEASURED
  assert(measstate_to_status(3) == 2);  // 预测 -> PREDICTED
  assert(measstate_to_status(1) == 3);  // 新建 -> NEW
  assert(measstate_to_status(0) == 0);  // 已删除 -> INVALID

  // ---- 存在概率档位 ----
  assert(prob_to_existence(0) == 0.0);
  assert(prob_to_existence(7) == 1.0);
  assert(prob_to_existence(3) > 0.5 && prob_to_existence(3) < 0.75);

  // ---- 朝向 deg -> rad ----
  RadarTargetIn ori_in;
  ori_in.ori_deg = 90.0;
  ori_in.rms_ori = 30;  // 10deg
  o = convert_radar_target(ori_in);
  assert(std::fabs(o.orientation - M_PI / 2) < 1e-9);
  assert(std::fabs(o.orientation_std - 10.0 * M_PI / 180.0) < 1e-9);

  std::printf("radar_objects_conversion tests OK\n");
  return 0;
}
