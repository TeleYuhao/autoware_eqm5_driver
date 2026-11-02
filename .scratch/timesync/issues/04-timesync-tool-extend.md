# 04: timesync 检查工具扩展

**What to build:** 扩展现有 δ 检查脚本：新增相机（图像戳）与毫米波（目标戳）相对 IMU 的 δ 统计维度；新增长时段（≥10 分钟）漂移趋势段（方向与速率估计）；对一次全传感器 mcap 录包输出单页报告，每传感器一行（mean/max/漂移结论），格式沿用既有 lidar−IMU 基准的口径。

**Blocked by:** 01（验收所用录包须来自已授时的系统）

**Status:** done（工具就绪；授时后实车包的最终基线数字待上车录包）

- [x] 对任意一次全传感器 mcap 录包输出单页 δ 报告，覆盖 IMU/雷达点云/相机/毫米波四类维度
- [x] 长时段段输出漂移方向与速率估计（用于评估步进阈值）
- [x] 用历史录包回归：lidar−IMU 数字与既有 2026-10-26 基准口径一致（不改变原维度算法）
- [x] 报告可一键运行（一条命令 + 录包路径）

## Comments

**2026-10-28 实现（timesync 集成分支）：**

- 新工具 `src/eqm5_ins570d/tools/timesync_report.py`（**原 timesync_check.py
  保留不动**，继续做 lidar−IMU 快检；新工具做全传感器单页报告）：
  - 维度：`*/pointcloud_raw_ex`（逐雷达）、`/sensing/camera/*/image/compressed`
    （逐相机）、`/sensing/radar/*/radar_objects`（前后毫米波），全部相对 IMU；
  - **免反序列化**：rosbag2 CDR 消息前 12 字节即 header.stamp（封装头 4B +
    sec/nsec 各 4B LE），直接抽戳——快，且不依赖可选消息包
    （autoware_sensing_msgs 开发机未装也不影响）；
  - 统计口径与旧工具一致（前向配对带符号 δ 的 mean/max + 首/尾 20% 窗口均值）；
  - 漂移估计：覆盖 ≥600s 时输出最小二乘斜率（ms/min），**仅对"传感器周期为
    IMU 周期整数倍"的维度解回绕后估计**（相机/激光 10Hz vs 100Hz ✓）；非整倍
    （毫米波 12/13.5Hz）相位走格会伪装成漂移，明确标"未估"，防止假结论。
- 合成测试 `test_timesync_report.py`（已知真值 mcap + 子进程断言）：lidar 恒
  +5ms→mean +5.0/斜率 0；camera +8ms 起点 +1.2ms/min 漂移→斜率 +1.200ms/min
  （回绕被正确展开）；radar 相位走格→标注周期非整倍未估。全过。
- **历史包回归**（`~/autoware_map/eqm5_20261022_113138`，322s）：旧工具合并
  lidar mean=8.4ms/max=156.4ms ↔ 新工具分雷达 front 8.2/135.8、left 7.9/135.8、
  rear 8.4/139.2、right 9.2/**156.4** —— 同口径 ✓；相机 7 路 mean +7.4~+11.4ms、
  毫米波 +7.7/+7.8ms 全部同簇（该包尚为主机时基时代，仅证明工具口径，不是
  授时后的基线）。
- **上车待办**：授时生效后录 ≥10 分钟全传感器包，跑本工具得到验收基线
  （相机/毫米波 δ 常数化 + 漂移率数字），入档 05 并回填 spec 验收②③。

**2026-10-29 换官方 ARS408 驱动跟进：**

- 毫米波话题 `/sensing/radar/*/radar_objects` → `/sensing/radar/*/objects`
  （`radar_msgs/RadarTracks`，仍以 std_msgs/Header 开头，免反序列化抽戳不受
  影响）；`timesync_report.py` 的 `RADAR_SUFFIX` 已改为 `"objects"`——旧包
  `*/radar_objects` 同样以 objects 结尾，历史录包回归口径不变，合成测试
  `test_timesync_report.py` 已同步并通过。
