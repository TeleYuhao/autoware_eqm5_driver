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
├── camera_drive/           # 相机 TZTEK 厂家 SDK 示例与脚本（ROS 2 发布已迁出；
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
│   ├── ops/                # 运维脚本（录包 rosbag_record.sh / 全停 stop_all_ros.sh / 分终端调试 start_all_sensors_terminals.sh / cyclonedds_eno1.xml）
│   ├── diag/               # 诊断与分析（eqm5_smoke_test.sh / analyze_trip.py / ins570d_diag/）
│   └── calib/              # 标定工具（calib_camera_latency.py 与合成单测）
├── docs/                   # ADR（0001 启动退役 / 0002 容器化+agnocast / 0003 单容器+相机硬件加速）、授时方案、agents 约定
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
ros2 launch eqm5_sensors_bringup eqm5_all.launch.py         # 缺省: 相机 jpeg + 4×雷达 + INS (radar/can 默认关)
ros2 launch eqm5_sensors_bringup eqm5_all_rgb8.launch.py    # 相机 raw(rgb8) + 全传感器 (radar/can 默认开; 栈在跑时加 can:=false)
# 编排 = INS 先启(输出 tee /tmp/eqm5_ins.log) → 授时门放行 → 其余组件并发拉起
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
ros2 launch eqm5_sensors_bringup sensors_all.launch.xml
```

**【遗留】** `tools/ops/start_all_sensors_terminals.sh`（分终端桌面调试）未随 ADR-0001 迁移：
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

一台 launch 默认在单个独立多线程组件容器 `/vanjee_container`（`rclcpp_components/component_container_mt`）内加载 4 路 `VanjeeRosWrapper` 组件，按配置文件区分 IP/端口，话题按绝对 namespace 归位（支持 `container_pkg`/`container_exec` 切 Agnocast 容器，或传 `standalone:=true` 退回 4 个独立 `vanjee_ros_wrapper_minimal` 进程）：

| 雷达 | 传感器 IP | 主机端口 | frame_id | 话题前缀 |
|---|---|---|---|---|
| 760 前 | 192.168.10.20 | 2001 | `front_lidar` | `/sensing/lidar/front/` |
| 760 后 | 192.168.10.30 | 3001 | `rear_lidar` | `/sensing/lidar/rear/` |
| 750 左 | 192.168.10.40 | 4001 | `left_lidar` | `/sensing/lidar/left/` |
| 750 右 | 192.168.10.50 | 5001 | `right_lidar` | `/sensing/lidar/right/` |

生产参数（4 份 yaml）默认仅发布下游实际消费的 `pointcloud_raw_ex`（Autoware 预处理链输入，PointXYZIRCAEDT，经 `publish_direct` 单次填充发布）；`pointcloud_raw`（厂家 XYZIRT）与 `packets` 默认设为 `false` 不再在 ROS 图中广告，需要对比/回放调试时可重开并同时受跨进程 DDS 与容器内进程内订阅计数门控。四份配置统一对齐 `8000000` 字节（8 MB）UDP 接收缓冲与 `polling_interval_ms: 50`（支持容器并行停机收敛）。

```bash
ros2 topic hz /sensing/lidar/front/pointcloud_raw_ex   # 期望 ~10 Hz
```

单独调试某一台时可用单雷达 launch：`vanjee_launch_all_hw.xml`。

### 2. 相机 ×7（GMSL / TZTEK SDK，`src/eqm5_camera`）

2026-11-24 实车核对：`camera_01/02/03/04/05/06/07` 依次为右环视、后视、前环视、左环视、前视 30°、后环视、前视 120°。话题编号与标定档案编号不同，完整对应见 [`src/eqm5_camera/README.md`](src/eqm5_camera/README.md#相机身份与标定档案2026-11-24-实车核对)。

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
采集缺省自由运行 `trigger_mode=0`（2026-12-07 起授时链优先：硬件触发初始化会盖掉 CPLD 时间寄存器使 GPRMC/PPS 死锁；freerun 下 camera_06/07 为触发依赖型不出流，两难待厂家，见 `docs/INS掉帧60Hz根因-SPI控制器运行时休眠.md` §7）；发布限流 `fps_cap` 缺省 10——只丢发布帧不改采集。

> **RT 护航（2026-11-11 实车根治，2026-11-13 归因勘误）**：静态符号审计证实
> `libgeccam` 本身不自建 RT 线程；旧版主线程设 `SCHED_RR 90` 后因 POSIX 默认
> `PTHREAD_INHERIT_SCHED` 遗传给 SDK 工作线程，曾把普通进程（rear 雷达/concat）
> 饿成突发式成批调度。现在节点线程默认 `SCHED_OTHER`（独立入口下设 env
> `EQM5_CAMERA_RT_PRIO=1..99` 可恢复旧版优先级），`camera.launch.py` 默认拉起
> `rt_demote_watchdog.sh` 每 2s 将残余 `SCHED_RR`/`SCHED_FIFO` 线程降级，防范实时
> 调度继承残余。全开形态实测：RR 线程 = 0，7 路相机满帧 9.7~9.9 Hz，雷达恢复
> 8.3~9.1 Hz 平滑到达。细节见 `src/eqm5_camera/README.md` 与 `docs/adr/0003-*.md`。

```bash
ros2 topic list | grep -E "compressed|image_raw|camera_info"   # 确认话题出现
ros2 topic hz /sensing/camera/camera_01/image/compressed       # 期望 ≈10 Hz（fps_cap）
```

> 参数/话题/QoS/时间戳补偿/raw 对接要点详见 `src/eqm5_camera/README.md`；
> 容器与 agnocast 车测历史指南已归档至 `docs/archive/容器化与agnocast车测指南.md`。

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
> `bash tools/diag/ins570d_diag/run_diag.sh`（双波特率各抓 5 分钟），随后
> `python3 tools/diag/ins570d_diag/summarize.py <结果目录>` 自动判根因并打印汇总。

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
| `/sensing/lidar/.../pointcloud_raw` | Vanjee 雷达（厂家格式，默认 `false` 关闭；重开受订阅门控） | 10.0 Hz ×4（重开时） |
| `/sensing/imu/imu_data` | INS570D | 100.1 Hz（std 1.9ms） |
| `/sensing/gnss/fix` | INS570D | 100.1 Hz |
| `/sensing/gnss/heading_deg` | INS570D | ~100 Hz |
| `/sensing/imu/twist` | INS570D | ~100 Hz |
| `/sensing/camera/camera_0N/image/compressed` | GMSL 相机 ×7（eqm5_camera，format:=jpeg） | ≈10 Hz（fps_cap；采集 30 Hz 硬件触发） |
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

**时间戳/时基**：主机钟由域控硬授时（`gpsd` + `/dev/pps1` → `chrony`）锁定到 UTC（INS 生产默认取消步进）；INS 取协议 GPS 时间，Vanjee 四台取域控 `eno1` PTP 同步后的设备采集时戳（`front` 12-04 翻转收口），相机取锚定 `CLOCK_REALTIME` 的 V4L2 捕获戳。全车时基总览、参数与排障见 `docs/ins570d-授时与时基统一方案.md` §6 及 `docs/授时v2-部署与验证说明.md`；录包后一键 δ 报告：`python3 src/eqm5_ins570d/tools/timesync_report.py <录包目录>`。
**INS 掉到 60Hz（相机运行一段时间后）**：根因为 SPI 控制器运行时休眠导致 WK2124 FIFO 溢出，已由系统服务 `eqm5-spi-awake.service` 修复，见 `docs/INS掉帧60Hz根因-SPI控制器运行时休眠.md`。

## Autoware 整机栈（0.53 全 GPU 形态，docker `autoware-eqm5`）

当前生产形态：**传感链 CUDA 5 节点 + 感知 CUDA（降采样/地面分割）+ TRT centerpoint，共享多线程容器 + 调优 CycloneDDS**（`/home/autoware/cyclonedds.xml`：FragmentSize 32kB + WhcHigh 8MB；台架与回放务必导出该 `CYCLONEDDS_URI`，否则多 MB 点云投递会塌陷；`agnocast` 仅保留作文档化选项）。详细票据与台架方法见 `.scratch/perf-headroom/issues/17-gpu-compute-full-utilization.md`。

### 树布局与覆盖顺序

容器 `autoware-eqm5` 内三棵树解析顺序为**后者覆盖前者**：`/home/autoware`（universe 0.53.2 + launcher）< `/home/eqm5/description`（`eqm5_vehicle_launch` / `eqm5_sensor_kit_launch` / **fork 版 `autoware_launch` 运行时权威**，改动须与 launcher 树同步）< `/home/eqm5/driver`（本仓）。

### 生产形态与常用旋钮（入口 `autoware_eqm5.launch.xml`）

- **点云预处理与拼接**：`use_cuda_pipeline:=true` + `use_cuda_ground_segmentation:=true`；`ring_outlier_filter` CPU/CUDA 两版均已兼容 760 降序与 750 升序方位角；`concat` 定版参数 `noise_window=0.15 / timeout_sec=0.25`（rear 760A 帧周期 99.950ms 相对 750E 100.000ms ±50ms 扫动，不再收紧）。
- **相机与融合**：旧解压脚本仍处理 `camera_01/02/04`，它们分别为右环视、后视、左环视，不能视作前向三相机（前向三台 = `camera_03/05/07`）。2026-11-24 台架融合链使用前视 `camera_07/05`；`roi_cluster_fusion` 段错误已随 OpenCV 4.8 隔离修复，`use_camera_lidar_fusion` 暂默认 `false`，标签写入尚待独立目标验证。
- **其余旋钮**：`use_agnocast`（默认 0）、`use_multithread`（默认 true）、`container_package_override` / `container_executable_override` / `container_prefix`（实验/gdb 调试用）。
- **台架标准脚本（宿主 `~/bench/`，容器内执行）**：`bench_fullstack_053.sh`（全栈 240s 验证）、`l1_sensing_replay.sh`（单链计费）、`bench_ab_v27.sh`（A/B 双跑）、`meter_budget.sh`（检测链标准计量态）。

## 录包

```bash
./tools/ops/rosbag_record.sh                    # 全部 28 个话题 → bags/eqm5_<时间戳>, Ctrl+C 停止
./tools/ops/rosbag_record.sh /media/ssd/demo    # 指定输出目录
./tools/ops/rosbag_record.sh auto 600           # 录 600 秒自动停止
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
