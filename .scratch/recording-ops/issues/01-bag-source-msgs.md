# 01: rosbag_record.sh 录包环境缺消息包——radar objects / can_raw 白录

**Status:** ready-for-agent

**问题（2026-11-05 日志实证，11-04 16:01 录包会话）：** 录包进程的
消息类型搜索路径只有 `[install/common_msgs_humble, /opt/ros/humble]`，
导致两条告警连刷：
- `Topic '/sensing/radar/front/objects' has unknown type 'radar_msgs/msg/RadarTracks'`
- `Topic '/sensing/radar/can_raw' has unknown type 'can_msgs/msg/Frame'`

**这两路话题一条都没录上**（订阅失败）——毫米波目标与 CAN 原始帧
在当日 bag 中缺失，录包核验清单（bag info 各路 count）里它们恒为 0。

**根因（2026-11-05 实查修正）：** **宿主机/容器环境不对称**——
- 驱动构建在容器内：容器 `/opt/ros/humble` 有 apt 包 `ros-humble-can-msgs`
  与 `ros-humble-radar-msgs`（CMakeCache 实证 `can_msgs_DIR=/opt/ros/humble/...`），
  故 pe_ars408_ros 构建成功
- 录包在宿主机跑（log 在 host `~/.ros/log`）：宿主机 `/opt/ros/humble`
  **没有**这两个 apt 包 → 类型解析失败
- 仓内 `radar_msgs_humble` 是旧自研驱动的自定义消息包（Radarobject/
  Sensorradar），与官方 radar_msgs/RadarTracks 无关，救不了这个场
- 脚本第 50 行注释"radar_msgs 系统包自带"是错的（在容器里对、宿主机错）

**Scope：**
- [x] 核对来源：radar_msgs/can_msgs 在宿主机需 `sudo apt install
      ros-humble-radar-msgs ros-humble-can-msgs`（ready-for-human，一条命令）
- [x] 脚本加起飞前类型自检：`ros2 pkg prefix` 探测 radar_msgs/can_msgs，
      解析不到 fail-fast 并打印安装提示（本轮完成）
- [x] 修正第 50 行错误注释（本轮完成）
- [ ] **上车**：宿主机装齐两个 apt 包后实测录 10s，`bag info` 确认
      radar objects / can_raw count > 0
- [ ] 可选：录制启动后自动核对各话题订阅成功再开始写盘

**Blocked by:** 无

## Comments

**2026-11-05 创建。** 11-04 的 bag 里这两路数据已丢失不可追，后续
录包必须先验订阅成功再开始录（脚本可加订阅成功自检后再启动 recorder）。
