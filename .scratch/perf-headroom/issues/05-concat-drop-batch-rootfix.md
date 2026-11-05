# 05: 拼接丢批根治——motion compensation + 时戳口径收敛

**Status:** needs-info（设计决策 + 实车前置）

**问题（2026-11-05 排查实证）：** 4 路雷达拼接 ~4-10% 周期丢批
（concatenate_data `transformed_raw_points nullptr`），当前配置组合是
根因链：
- `is_motion_compensated=false`（畸变矫正关，twist 通路未接通——开着会
  整帧丢弃）
- `use_sensor_time=false`：4 路全部用主机收包时戳，UDP 批读抖动直接进时戳
- `matching_strategy=advanced` + 噪声窗放宽到 50ms（0.01 时实车大面积失败）——
  窗口越宽，算力抖动越容易把不同步周期"错配"或整窗超时

**根治方向（两步，依赖关系明确）：**
1. 接通 `/vehicle/status/velocity_status` → pose_twist_estimator → 畸变矫正，
   开 `is_motion_compensated=true`（消除运动畸变后，对时戳精度要求下降）
2. INS 时戳口径收敛：GPS 授时恢复后（timesync 票 06）评估改用传感器时间 +
   PTP/授时门收紧，把 50ms 噪声窗逐步收窄

**Scope：**
- [ ] 盘点 velocity_status 断点（INS imu/twist → vehicle velocity_converter 链）
- [ ] 设计+实现畸变矫正数据通路，上车开 motion compensation 验证丢批率
- [ ] 逐步收窄噪声窗（50ms → 20ms → 10ms），每档实测丢批率
- [ ] 目标：全栈运行丢批 <1%（当前 4-10%）

**Blocked by:** timesync 票 06（INS GPS 授时恢复）；实车验证

## Comments

**2026-11-05 创建。** 丢批与算力互相放大：丢批→下游重启匹配→瞬时负载
尖峰→更多丢批。先修口径（本票）比单纯堆算力（02 voxel）更根本，
两者不冲突。
