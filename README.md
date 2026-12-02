# EQM5 车端传感器驱动 (official_driver)

红旗 EQM5 自动驾驶改装车的车端传感器驱动集合，基于 **ROS 2 Humble**，
目标平台为车机 NVIDIA Jetson (aarch64, JetPack 6 / R36)。整车传感器配置：

| 传感器 | 型号 / 数量 | 接口 | 驱动包 |
|---|---|---|---|
| 激光雷达 | Vanjee 760 前/后 + Vanjee 750 左/右 (4 线) | 以太网 (192.168.10.0/24) | `src/nebula_vanjee` |
| 环视相机 | GMSL 相机 ×7 (TZTEK 套件) | GMSL 解串器 (max9296) | `src/eqm5_camera`（ROS 2 包，SDK vendored） |
| 组合导航 | 导远 INS570D ×1 | 串口 `/dev/ttysWK1` | `src/eqm5_ins570d` |
| 线控底盘 | VCU/ABS/ESC/BCM CAN 反馈 + ACU 控制 ×1 | SocketCAN `can0` (500 kbit/s) | `src/can_board_driver` |
| 毫米波雷达 | Continental ARS408 前/后 ×2 | CAN (`can1`, 2026-10-22 实测) | `src/ars408_driver`（官方驱动） |

数据均按 Autoware 车端话题规范发布（`/sensing/...`），可直接对接
Autoware 感知/定位链路。

## 目录结构

```
official_driver/
├── camera_drive/           # 相机 TZTEK SDK 原料/工具/历史 demo（ROS2 发布已迁出；
│   └── tztek_camera.sh     #   ros2 分支为薄壳转发 launch，其余 demo/rtsp/diag 功能不变）
├── src/
│   ├── eqm5_camera/        # 7 路 GMSL 相机 ROS 2 驱动（单节点 compressed/raw + camera_info，仅 aarch64 编）
│   ├── eqm5_sensors_bringup/ # 双 launch 编排：eqm5_all(完整外场,ADR-0001) + sensors_all(采集场景)
│   ├── nebula_vanjee/      # 4×Vanjee 激光雷达驱动（基于 Autoware nebula 框架）
│   ├── eqm5_ins570d/       # INS570D 组合导航 rclcpp 驱动（BDDB0B 私有协议解析）
│   ├── can_board_driver/   # 线控底盘 CAN 驱动（03Ax 反馈解析 + 0x30x 控制编码）
│   ├── eqm5_vehicle_interface/ # Autoware 车辆接口桥接层（control_cmd/status ↔ controllon/controllat/actuator）
│   ├── ars408_driver/      # ARS408 前/后毫米波雷达（官方驱动 tier4/ars408_driver + id_base 分址补丁）
│   ├── common_msgs_humble/ # 自定义消息（Controllon/Controllat/Actuator 等）
│   ├── radar_msgs_humble/  # 万集风格雷达消息（Sensorradar，旧驱动遗留，供旧录包回放）
│   ├── autoware_sensing_msgs/ # Autoware 感知消息（GnssInsOrientation 等，eqm5_ins570d 依赖）
│   ├── diagnostic_updater/ # 诊断依赖库
│   ├── nebula_core/        # nebula 框架核心（雷达驱动依赖）
│   └── autoware_cmake/     # 构建基础设施
├── tools/
│   └── ins570d_diag/       # INS570D 频率诊断（双波特率抓包 + 5 类根因自动判定）
├── start_all_sensors_terminals.sh # 【遗留待退役】分终端调试脚本（未随 ADR-0001 迁移，建议改用上方 launch）
├── docs/                   # ADR（启动退役/容器化+agnocast）、授时方案
└── install/ build/ log/    # colcon 产物（不应上传仓库）
```

## 环境要求

- 车机：NVIDIA Jetson (aarch64)，JetPack 6（`/opt/ros/humble` 已安装）
- 网口 `eno1` 配置为 `192.168.10.88/24`（与 4 台雷达同网段，雷达→主机 UDP 直连）
- SocketCAN `can0` 已拉起且 500 kbit/s（`ip -details link show can0` 查看）
- SocketCAN `can1`（毫米波 ARS408，接法/波特率上车实测，见包内 README）
- 串口 `/dev/ttysWK1` 可读写（INS570D）
- 相机设备权限：宿主机一次性 `sudo bash src/eqm5_camera/scripts/setup_env.sh`
  （udev + systemd oneshot，重启后持续生效；SDK 库随包自带，不再拷 `/usr/lib`）

## 编译

```bash
# ROS 包（车机或 x86 humble 环境均可）
cd official_driver
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

# 相机包（TZTEK SDK vendored 于包内，仅 aarch64 车机编译；x64 开发机自动跳过）：
# 整仓 colcon build 已包含；单包重编：
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release --packages-select eqm5_camera
```

> ⚠️ **必带 `-DCMAKE_BUILD_TYPE=Release`**：colcon 构建类型默认空 = -O0 无优化
> 运行（2026-11-10 文档对齐审计实证：车机 driver/description 两树曾整树空
> build type，传感驱动全量无优化运行）。车机（Jetson）整仓编译在
> `autoware-eqm5` 容器内做（宿主仓库挂载为容器 `/home/eqm5/driver`）：
> `docker exec autoware-eqm5 bash -c 'source /opt/ros/humble/setup.bash && cd /home/eqm5/driver && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release'`。
> 容器以 root 运行，`build/ install/ log/` 为 root 属主属正常，宿主机普通
> 用户直编会权限拒绝。容器内无 `/opt/autoware`，消息层靠仓内 vendored 包
> （`eqm5_vehicle_interface` 全量可编、无需 skip）。

> `eqm5_vehicle_interface` 是仓库内唯一依赖 Autoware 消息层
> （`autoware_control_msgs`/`autoware_vehicle_msgs`）的包：X1 上先
> `source /opt/autoware/setup.bash` 再整仓构建；开发机需先挂
> `~/Code/Autoware_tools/autoware_msgs_prebuilt` 预编译层，纯传感器环境可
> `--packages-skip eqm5_vehicle_interface`，详见包内 README。

编译前可先跑无 ROS 依赖的协议自检（可选，g++ 即可跑）：

```bash
bash src/can_board_driver/selftest.sh    # 0x301/0x303 编码自测
bash src/eqm5_ins570d/selftest.sh        # INS 协议解析自测（2026-12-02 实测 183 项全过；旧文 136 过时）
bash src/ars408_driver/selftest.sh       # ARS408 官方解析器合成帧自测
bash src/eqm5_camera/selftest.sh         # 相机六段守卫（纯逻辑/字节序/语法/接线/树清洁/口径 lint）
```

> **push 门禁**：推 main / 开 PR 即触发 GitHub Actions（`.github/workflows/selftest.yml`）
> 在 `ros:humble-ros-base` 容器跑 can/ins/camera 三包 selftest，红则门禁拦截
> （2026-11-12 retro：车端提交曾带红集成断言落库无人接住）。

## 一键启动

**标准入口（ADR-0001：bash 编排已退役，统一 ros2 launch）**：

```bash
ros2 launch eqm5_sensors_bringup eqm5_all.launch.py
# 编排 = INS 先启(输出 tee /tmp/eqm5_ins.log) → 授时门放行 → camera/lidar 并发拉起
# （radar/can 2026-11-11 起默认不启，见下方开关说明）
```

常用 launch 参数（均可不设）：

```bash
ros2 launch eqm5_sensors_bringup eqm5_all.launch.py \
    camera_mask:=223 camera_fps_cap:=10 camera_format:=raw   # 相机掩码/限流/格式
ros2 launch eqm5_sensors_bringup eqm5_all.launch.py can_mode:=0      # 底盘模式 0 自动/1 纵标/2 横标
ros2 launch eqm5_sensors_bringup eqm5_all.launch.py ins_port:=/dev/ttysWK1 ins_baud:=115200
ros2 launch eqm5_sensors_bringup eqm5_all.launch.py radar:=true      # 毫米波(默认 false,见下)
ros2 launch eqm5_sensors_bringup eqm5_all.launch.py can:=true        # 底盘 CAN(默认 false,见下)
ros2 launch eqm5_sensors_bringup eqm5_all.launch.py \
    ins_sync_host_clock:=false gate_timeout_s:=0   # 数据链可用性模式: 跳过授时门直接放行,不步进(2026-12-02 票 07 步1 起生产默认即不下发步进,此组合=默认+跳门)
ros2 launch eqm5_sensors_bringup eqm5_all.launch.py \
    ins_sync_host_clock:=true                      # 应急恢复步进: 保授时门,须先停其余传感器防跨步进(ADR-0004 第 4 条,票 07)——与上一条效果不同,不得混用
ros2 launch eqm5_sensors_bringup eqm5_all.launch.py gate_timeout_s:=120   # 授时门超时放宽
```

> **radar/can 默认不启（2026-11-11 实车实证，cb8cba2）**：lidar 感知模式下
> `/sensing/radar/*` 订阅者恒 0，`socket_can_receiver` + 2× ars408 ≈27% CPU
> 纯死重——切 `lidar_radar_fusion` 感知模式时 `radar:=true` 开回；`can:=false`
> 是因 Autoware 栈 `launch_vehicle_interface:=true` 已自带 can_board_driver，
> 双开会重复发帧（实证），仅采集/录底盘数据时才 `can:=true`。
> `sensors_all.launch.xml` 同样 `radar:=false` 默认。

> **授时编排**：INS 最先启动，其余组件等"授时门"放行后并发拉起
> （等 GPS 步进完成或 δ 收敛，默认 60s 超时告警放行不阻塞出车），
> 让雷达/相机等跟随主机钟的传感器不跨越时钟步进。
> 决策与后果（INS 日志路径、can0 前置、停止方式）见 `docs/adr/0001`。

**采集/录包场景**（不含相机/CAN/授时门，雷达默认不启 `radar:=true` 开回；
与 Autoware 栈互斥——栈内已带 LiDAR 驱动勿双开）：

```bash
ros2 launch eqm5_sensors_bringup sensors_all.launch.xml sync_host_clock:=true
```

**【遗留】** `start_all_sensors_terminals.sh`（分终端桌面调试）未随 ADR-0001 迁移：
相机分支经薄壳仍可用，但编排/停止口径已过时，建议改用上方 launch（待退役）。

⚠️ **安全提示**：`can_board_driver` 会以 10ms 周期向底盘 VCU 发送控制帧
（0x301/0x302/0x303）。无上位机指令时按看门狗逻辑只发"无请求"并保持反馈，
但实车调试时请确保有安全员随时接管（制动踏板/静止切档为永久接管）。

## 分传感器手动启动

### 1. 激光雷达 ×4（Vanjee 760 前/后 + 750 左/右）

```bash
source install/setup.bash
ros2 launch nebula_vanjee vanjee_eqm5_all.launch.xml
```

一台 launch 拉起 4 个节点实例，按配置文件区分 IP/端口，话题按 namespace 归位：

| 雷达 | 传感器 IP | 主机端口 | frame_id | 话题前缀 |
|---|---|---|---|---|
| 760 前 | 192.168.10.20 | 2001 | `front_lidar` | `/sensing/lidar/front/` |
| 760 后 | 192.168.10.30 | 3001 | `rear_lidar` | `/sensing/lidar/rear/` |
| 750 左 | 192.168.10.40 | 4001 | `left_lidar` | `/sensing/lidar/left/` |
| 750 右 | 192.168.10.50 | 5001 | `right_lidar` | `/sensing/lidar/right/` |

每路输出两个点云话题：`pointcloud_raw_ex`（Autoware 预处理链输入，
PointXYZIRCAEDT）和 `pointcloud_raw`（厂家 XYZIRT，自检/对比用）。

```bash
ros2 topic hz /sensing/lidar/front/pointcloud_raw_ex   # 期望 ~10 Hz
```

单独调试某一台时可用单雷达 launch：`vanjee_launch_all_hw.xml`。

### 2. 环视相机 ×7（GMSL / TZTEK SDK，`src/eqm5_camera`）

```bash
# 一次性系统准备（宿主机；udev + systemd oneshot，重启后持续生效）
sudo bash src/eqm5_camera/scripts/setup_env.sh

source install/setup.bash
ros2 launch eqm5_camera camera.launch.py                    # 缺省 = 7 路 jpeg @10fps（旧命令等价）
ros2 launch eqm5_camera camera.launch.py mask:=15           # 只启用 0~3 号（掩码口径见根 GLOSSARY.md）
ros2 launch eqm5_camera camera.launch.py format:=raw        # raw rgb8 直喂（Autoware 侧切换清单见包 README）
ros2 launch eqm5_camera camera.launch.py wait_gate:=true    # 等 INS 授时门放行（单独起相机时）
```

旧命令 `./tztek_camera.sh ros2 223 10 [raw]` 仍可用（薄壳转发上方 launch，
参数原样映射）；脚本其余功能（demo/jpg/rtsp/show/init/parm/diag）不变。
采集为硬件触发 10 Hz（`trig_fps`），发布限流 `fps_cap` 缺省 10——只丢发布帧不改采集。

> **RT 护航（2026-11-11 实车根治，cb8cba2）**：TZTEK `libgeccam` 内部 20+ 线程
> 写死 `SCHED_RR 90` 独占实时调度，曾把普通进程（rear 雷达/concat）饿成突发式
> 成批调度。现在自家线程默认 `SCHED_OTHER`（env `EQM5_CAMERA_RT_PRIO=1..99`
> 可恢复旧版 90），`camera.launch.py` 默认拉起 `rt_demote_watchdog.sh` 每 2s
> 把 SDK 进程内残余 RR/FIFO 线程降级（设 RT_PRIO 时自动退避）。全开形态实测：
> RR 线程 = 0，7 路相机满帧 9.7~9.9 Hz，雷达恢复 8.3~9.1 Hz 平滑到达。
> 细节见 `src/eqm5_camera/README.md`。

```bash
ros2 topic list | grep -E "compressed|image_raw|camera_info"   # 确认话题出现
ros2 topic hz /sensing/camera/camera_01/image/compressed       # 期望 ≈10 Hz（fps_cap）
```

> 参数/话题/QoS/时间戳补偿/agnocast 车测入口详见 `src/eqm5_camera/README.md` 与
> `src/eqm5_camera/docs/容器化与agnocast车测指南.md`；历史定制（修改①~⑤）见
> `camera_drive/camera_drive_ros2_修改说明.md`。

### 3. 组合导航 INS570D（IMU + GNSS）

```bash
source install/setup.bash
ros2 launch eqm5_ins570d ins570d.launch.py                     # 默认 115200
ros2 launch eqm5_ins570d ins570d.launch.py baudrate:=230400    # 备选波特率
```

发布话题：

| 话题 | 类型 | 说明 |
|---|---|---|
| `/sensing/imu/imu_data` | `sensor_msgs/Imu` | **实测 ~100 Hz**（88B 帧@115200），FLU 轴系，RELIABLE QoS（对接畸变校正链） |
| `/sensing/gnss/fix` | `sensor_msgs/NavSatFix` | 经纬度/海拔/定位状态（固定解用 1e-8 高精度档） |
| `/sensing/gnss/heading_deg` | `std_msgs/Float64` | NED 罗盘航向，人工判读用 |
| `/sensing/imu/twist` | `geometry_msgs/TwistStamped` | NED→ENU 速度 |

```bash
ros2 topic hz /sensing/imu/imu_data        # 期望 95~105 Hz（2026-10-22 实测 100.1 Hz）
ros2 topic echo /sensing/gnss/fix --once   # 检查经纬度/定位状态
```

> ⚠️ 波特率/帧率说明：**2026-10-22 实车实测：设备输出 88B 帧@100Hz@115200，
> XOR 失败率 ~0.5%，带宽占用 77%，115200 配置正确，正常范围 95~105 Hz。**
> 150Hz@88B 需 132 kbit/s，115200 波特率物理上不可达——如需 150Hz 须改设备
> 输出配置并换 230400。历史抓包出现过 ~60Hz（设备侧输出频率变化，非驱动问题）。
> 两档波特率均为 launch 参数；如需复检，一键诊断：
> `bash tools/ins570d_diag/run_diag.sh`（双波特率各抓 5 分钟），随后
> `python3 tools/ins570d_diag/summarize.py <结果目录>` 自动判根因，
> 结果回填 `tools/ins570d_diag/REPORT.md`。

### 4. 线控底盘 CAN（can_board_driver）

```bash
source install/setup.bash
ros2 launch can_board_driver can_board_driver.launch.py                # 自动驾驶模式
ros2 launch can_board_driver can_board_driver.launch.py control_mode:=1  # 纵向标定(不控横向)
```

- 解析 VCU1/VCU2/ABS1/ESC1/CDS1/BCM1/GW1（0x3Ax）反馈，10 Hz 发布 `/actuator`
- 订阅上位机 `/controllon`、`/controllat` 指令，10ms 周期发送 ACU 0x301/0x302/0x303
- 指令看门狗 500ms：超时未收到有效指令即释放执行器（No_Request）
- 自动模式进出为瞬时按钮事件（模式由底盘锁存）：按下 BCM1 MainSwitch 进入；
  踩刹车 / CDS1 任一通道接管 Active / 按下 CancelSwitch 退出。节点启动即"愿意
  自动"，上位机发布有效指令后即开始发帧（由 500ms 看门狗把关）
- `rx_only:=true` 只解析反馈不发控制帧（与原版驱动并跑对比用）

```bash
ros2 topic hz /actuator            # 期望 10 Hz 底盘反馈
ros2 topic echo /actuator --once   # 车速/档位/EPB 等
```

### 5. 毫米波雷达 ×2（Continental ARS408 前/后）

```bash
source install/setup.bash
sudo apt install ros-humble-ros2-socketcan                # 接收端依赖（车机一次）
ros2 launch pe_ars408_ros ars408.launch.py                 # 前+后两实例（含 can1 接收端）
ros2 launch pe_ars408_ros ars408.launch.py start_rear:=false  # 只启前向
CAN_IF=can1 bash src/ars408_driver/scripts/vehicle_test.sh    # 上车一键测试
```

2026-10-29 起换用 Continental 官方驱动（tier4/ars408_driver，包名
`pe_ars408_ros`，本地改动见包内 README）：

| 话题 | 类型 | 内容 |
|---|---|---|
| `/sensing/radar/can_raw` | `can_msgs/Frame` | can1 原始帧（ros2_socketcan 接收端），前后共用 |
| `/sensing/radar/{front,rear}/objects` | `radar_msgs/RadarTracks` | 目标列表（`id_base` 0x600/0x610 分址，frame `radar_front/rear_link`） |

```bash
ros2 topic hz /sensing/radar/front/objects   # 期望 ≈13.5 Hz（参考旧驱动 2026-10-22 实测）
```

> ⚠️ 上车确认项（详见包内 README）：candump 需有 0x201 状态帧（官方解析器
> 先收 0x201 才发布）；只收 0x601-0x609 cluster 的话需发 0x200 切回 object
> 输出；`radar_front/rear_link` 外参 TF（后向 yaw≈-175.5°，与前向约定一致）。

### 6. Autoware 车辆接口桥接（eqm5_vehicle_interface）

```bash
source install/setup.bash
ros2 launch eqm5_vehicle_interface vehicle_interface.launch.xml   # 台架单测，默认 rx_only:=true
```

- 订阅 Autoware 指令（`/control/command/control_cmd`、`gear_cmd`、
  `turn_indicators_cmd`、`hazard_lights_cmd`、`emergency_cmd`），译成
  `/controllon`、`/controllat` 发给 can_board_driver
- 订阅 `/actuator`，发布 `/vehicle/status/{velocity,steering,gear,turn_indicators,hazard_lights}_status`
- engage 闭环（2026-11-05）：服务端 `/control/control_mode_request`
  （应答 AUTONOMOUS/MANUAL）+ `/vehicle/status/control_mode` 10Hz 心跳，
  对接 `operation_mode_transition_manager`；`gate_control_by_mode` 参数
  （默认 false）上车验证后开启模式门禁
- 双层看门狗：桥接 0.5 s（Autoware 静默 → `isvalid=0` 零值指令）+ 驱动 500 ms
- **实车权威入口是 `eqm5_vehicle_launch` 的 `vehicle_interface.launch.xml`**
  （rx_only 安全门、M3 切换流程见 ADR-0003），本包 launch 仅台架用
- M3 前待补：上车标定（转向比/踏板映射，`.scratch/m3-autonomy-readiness/`）；
  验收清单见包内 README

## 数据话题速查

| 话题 | 来源 | 频率（2026-10-22 全系统实测） |
|---|---|---|
| `/sensing/lidar/{front,rear,left,right}/pointcloud_raw_ex` | Vanjee 雷达 | 10.0 Hz ×4（std ≤4ms） |
| `/sensing/lidar/.../pointcloud_raw` | Vanjee 雷达（厂家格式） | 10.0 Hz ×4 |
| `/sensing/imu/imu_data` | INS570D | 100.1 Hz（std 1.9ms） |
| `/sensing/gnss/fix` | INS570D | 100.1 Hz |
| `/sensing/gnss/heading_deg` | INS570D | ~100 Hz |
| `/sensing/imu/twist` | INS570D | ~100 Hz |
| `/sensing/camera/camera_0N/image/compressed` | GMSL 相机 ×7（eqm5_camera，format:=jpeg） | ≈10 Hz（fps_cap；采集 10 Hz 硬件触发） |
| `/sensing/camera/camera_0N/image_raw` | GMSL 相机 ×7（format:=raw，rgb8 直喂） | ≈10 Hz（6.2MB/帧，需 CycloneDDS SHM） |
| `/sensing/camera/camera_0N/camera_info` | GMSL 相机 ×7 | 随图像同戳发布 |

> 前两行**二选一**（`format` 参数决定，每路相机只建一条发布链，不同时发布）；
> 会同时看到 `compressed` 与 `image_raw` 的唯一场景 = 驱动跑 jpeg + Autoware 侧
> 解压链还在（解压链输也叫 image_raw）——即修改⑤警告的切换期双发冲突，禁止。
| `/actuator` | 底盘 CAN 反馈 | 9.9 Hz |
| `/vehicle/status/{velocity,steering,gear,turn_indicators,hazard_lights}_status` | eqm5_vehicle_interface（/actuator 译出） | 10 Hz（随 /actuator） |
| `/vehicle/status/control_mode` | eqm5_vehicle_interface（engage 心跳） | 10 Hz |
| `/sensing/radar/{front,rear}/objects` | ARS408 毫米波（radar_msgs/RadarTracks，官方驱动） | ~13.5 Hz ×2（官方驱动上车后复测） |
| `/controllon` `/controllat`（订阅） | 上位机 | — |

**时间戳/时基**：IMU/GNSS 为 GPS 时基（INS570D 协议时间），其余传感器跟随
Jetson 主机钟（由 INS GPS 步进授时）。全车时基继承关系、参数一览、回滚方式
见 `docs/ins570d-授时与时基统一方案.md` §6；录包后一键 δ 报告：
`python3 src/eqm5_ins570d/tools/timesync_report.py <录包目录>`。

## Autoware 整机栈（0.53 全 GPU 形态，docker `autoware-eqm5`）

2026-11 完成 0.51→0.53.2 迁移 + GPU 算力充分化（票据
`.scratch/perf-headroom/issues/17-gpu-compute-full-utilization.md`）。
当前生产形态一句话：**传感链 CUDA 5 节点 + 感知 CUDA（公共降采样/地面分割）
+ TRT centerpoint，共享多线程容器 + 调优 CycloneDDS**——回放全栈
concat 7.1~8.0 Hz，全机 CPU 23.8%（12 核大量富余），GPU GR3D 均值 ~10%。

### 树布局与覆盖顺序（改动前必读）

容器 `autoware-eqm5` 内三棵源码树，`ros2 pkg prefix` 解析顺序为**后者覆盖前者**：

| 容器内路径 | 内容 | 宿主路径 |
|---|---|---|
| `/home/autoware` | universe 0.53.2 + launcher（overlay 安装于 `install/`） | `/home/nvidia/autoware` |
| `/home/eqm5/description` | **fork**：`eqm5_vehicle_launch`（整机入口）、`eqm5_sensor_kit_launch`（传感 launch）、**fork 版 `autoware_launch`（覆盖 launcher 树同名包，运行时权威）** | `/home/nvidia/autoware_eqm5/eqm5_description` |
| `/home/eqm5/driver` | 本仓库安装 | `/home/nvidia/eqm5_driver/official_driver` |

⚠️ `pointcloud_container.launch.py` 等 autoware_launch 文件在 fork 与 launcher
**两棵树各有一份，fork 版是运行时权威**——补丁必须两树同步（均 symlink-install，
改源码即生效，无需重编）。

### 生产形态组成

- 传感：`use_cuda_pipeline:=true`（默认）→ 4× `cuda_pointcloud_preprocessor`
  + `cuda_concatenate_and_time_sync`，替代原 CPU 13 节点链；点云全程驻留 GPU
  （cuda_blackboard 同进程指针直传）；空云率已归因录包丢帧（见已知问题节）
- 感知：公共降采样 CUDA + 地面分割 CUDA（`use_cuda_ground_segmentation:=true`）
  + centerpoint TRT（模型 v4.1，`data_path:=.../ml_models`）
- 相机接线：camera_01/02/04 三相机 + `camera_info_fixed`（rect 流 ~10 Hz；
  融合链 `use_camera_lidar_fusion` 当前 false，见下方已知问题）

### 传输决策（票 17 v27 归因终局）

**生产 = 调优 DDS**（`/home/autoware/cyclonedds.xml`：FragmentSize 32kB +
WhcHigh 8MB）。⚠️ 默认 DDS 配置会把 4.8MB×10Hz×4 路的多 MB 投递塌陷到
~2.6 Hz——任何台架/诊断务必 `export CYCLONEDDS_URI=file:///home/autoware/cyclonedds.xml`。

agnocast 零拷贝为文档化选项（`use_agnocast` 入口一行切换，资产保留），
不切生产的实测依据：关键链路 preproc→concat→groundseg→centerpoint 在两种
形态下都已走 cuda_blackboard 同进程零拷贝，agnocast 仅覆盖 bag/驱动→前处理
的输入跳，输入桥的 shm 拷贝反使全栈 -10%（执行器因素已排除：CIE vs mt
同日对照 8.00 vs 8.00 Hz 持平）。

### launch 旋钮速查（入口 `autoware_eqm5.launch.xml`）

| 参数 | 默认 | 说明 |
|---|---|---|
| `use_cuda_pipeline` | true | 传感链 CUDA 5 节点 |
| `use_cuda_ground_segmentation` | true | 地面分割 CUDA |
| `use_camera_lidar_fusion` | false | 段错误已修复（2026-11-08 OpenCV 治理，票 18）；输出链路台架确认后回 true |
| `use_agnocast` | 0（入口写死 value） | 零拷贝中间件，选项 |
| `use_multithread` | true | 容器执行器（false=单线程，实验用） |
| `container_package_override` / `container_executable_override` | 空 | 覆盖容器实现（A/B 对照用） |
| `container_prefix` | 空 | 容器 gdb 前缀（崩溃定位用） |

### 台架脚本（宿主 `/home/nvidia/`，容器内执行）

- `bench_fullstack_053.sh` — 全栈 240s bag + 话题探针 + GR3D 统计（生产形态验证标准件）
- `l1_sensing_replay.sh` — L1 传感单链计费台架
- `bench_ab_v27.sh` — 同日同条件 A/B 双跑（执行器/传输对照）
- 空云探针 `/tmp/empty_probe.py`（容器内）— concat 空帧归因（输入侧宽度+戳差）

### 已知问题（2026-11-08 台架态）

- `roi_cluster_fusion_node` 段错误**已修复**（根因 /lib OpenCV 4.8 污染，
  32 包治理重编，票 18）；输出链路端到端已确认（融合输出 6.7~7.1Hz/
  750~860KB/s 三连复现），默认翻转待出车窗口
- bench 内 4× `vanjee_ros_wrapper_node` 启动即崩（无雷达硬件 UDP，回放不受影响，良性）
- concat 前后雷达缺失已修复：根因 **ring_outlier_filter 只认 ring 内
  方位角升序**，而 Vanjee 760（前/后）为降序输出——整云被判野点剔零
  （票 19，补丁 upstream-0003）；CPU/CUDA 两版均已修复，生产 CUDA 链
  已恢复四雷达（拼接 33~36 万点/帧）
- concat 匹配参数已定版 **noise_window 0.15 / timeout_sec 0.25**（2026-11-11
  A/B 实证：0.45=10.10Hz 但帧龄 p50 312/p90 490ms 取旧数据；0.25=9.27Hz
  时延封顶更优——迟到 250~450ms 的帧对控制无用；参数在 description 侧
  sensor_kit 的两个 `*concatenate_and_time_sync_node.param.yaml`）。
  帧率缺口归因：concat 7.2Hz 瓶颈 = 760A 驱动层丢帧 14~16%（四源在桶率
  front 86%/rear 84%），concat 本身 99% 效率无罪
- 聚类/objects 话题在无定位（无 map TF）台架下被 lanelet 过滤器拦截，属台架伪影

## 录包

```bash
./rosbag_record.sh                    # 全部 28 个话题 → bags/eqm5_<时间戳>, Ctrl+C 停止
./rosbag_record.sh /media/ssd/demo    # 指定输出目录
./rosbag_record.sh auto 600           # 录 600 秒自动停止
```

- 覆盖：4× 激光雷达 `pointcloud_raw_ex`、IMU/GNSS 全部话题、底盘 `/actuator`、
  毫米波 ×2（`objects` RadarTracks）+ `/sensing/radar/can_raw` 原始帧、
  7× 相机压缩图 + camera_info（**format:=raw 模式下话题为 image_raw，
  录包前核对该脚本话题清单**是否已切）
- 实测带宽 ~130 MB/s ≈ **0.5 TB/小时**（点云占 90%），mcap 存储、4GB 自动分片；
  车机 NVMe（1.7T 空闲）约可连续录 3 小时
- 回放 `ros2 bag play <目录>`；录完看 `Total lost` 比例（启动瞬间的 BEST_EFFORT
  丢弃属正常，持续偏高则减少同时录制的话题）
- 已知：`/sensing/gnss/heading_deg` 因 launch 未重映射实际发布在
  `/ins570d/heading_deg`（待修）；录包脚本会自动补齐 msg 包路径
  （`common_msgs_humble`/`radar_msgs_humble` 未被 setup.bash 链入 AMENT_PREFIX_PATH）

## 常见问题

- **雷达无数据**：确认 `eno1` 为 `192.168.10.88/24`，`ping 192.168.10.20` 通；
  雷达为 UDP 直连主机端口，防火墙需放行 2001/3001/4001/5001。
- **CAN 无反馈**：`ip -details link show can0` 确认 `UP` 且 `bitrate 500000`；
  未拉起时 `sudo ip link set can0 up type can bitrate 500000`。
- **相机启动报权限错误**：宿主机跑一次
  `sudo bash src/eqm5_camera/scripts/setup_env.sh`（udev+systemd，重启持续生效）；
  容器内用 `src/eqm5_camera/container/check_env.sh` 自检。旧 `tztek_camera.sh`
  的 sudo 流程仅剩 demo/rtsp 等分支需要。
- **INS 无数据**：确认串口 `/dev/ttysWK1` 存在；两个波特率（115200/230400）
  都试一次，节点日志每 5s 打一行帧统计可判断。
  
https://github.com/TeleYuhao/autoware_eqm5_driver.git
