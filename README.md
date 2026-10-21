# EQM5 车端传感器驱动 (official_driver)

红旗 EQM5 自动驾驶改装车的车端传感器驱动集合，基于 **ROS 2 Humble**，
目标平台为车机 NVIDIA Jetson (aarch64, JetPack 6 / R36)。整车传感器配置：

| 传感器 | 型号 / 数量 | 接口 | 驱动包 |
|---|---|---|---|
| 激光雷达 | Vanjee 760 前/后 + Vanjee 750 左/右 (4 线) | 以太网 (192.168.10.0/24) | `src/nebula_vanjee` |
| 环视相机 | GMSL 相机 ×7 (TZTEK 套件) | GMSL 解串器 (max9296) | `camera_drive/` (非 ROS 包) |
| 组合导航 | 导远 INS570D ×1 | 串口 `/dev/ttysWK1` | `src/eqm5_ins570d` |
| 线控底盘 | VCU/ABS/ESC/BCM CAN 反馈 + ACU 控制 ×1 | SocketCAN `can0` (500 kbit/s) | `src/can_board_driver` |
| 毫米波雷达 | Continental ARS408 前/后 ×2 | CAN (`can1` / CANET UDP 桥) | `src/eqm5_ars408` |

数据均按 Autoware 车端话题规范发布（`/sensing/...`），可直接对接
Autoware 感知/定位链路。

## 目录结构

```
official_driver/
├── camera_drive/           # 7 路 GMSL 相机驱动（TZTEK SDK，独立可执行，非 ROS 包）
│   └── tztek_camera.sh     # 相机入口脚本（初始化 / 取图 / ROS2 发布）
├── src/
│   ├── nebula_vanjee/      # 4×Vanjee 激光雷达驱动（基于 Autoware nebula 框架）
│   ├── eqm5_ins570d/       # INS570D 组合导航 rclcpp 驱动（BDDB0B 私有协议解析）
│   ├── can_board_driver/   # 线控底盘 CAN 驱动（03Ax 反馈解析 + 0x30x 控制编码）
│   ├── eqm5_ars408/        # ARS408 前/后毫米波雷达（双发布 Sensorradar + autoware RadarObjects）
│   ├── common_msgs_humble/ # 自定义消息（Controllon/Controllat/Actuator 等）
│   ├── radar_msgs_humble/  # 万集风格雷达消息（Sensorradar）
│   ├── autoware_sensing_msgs/ # Autoware 感知消息（RadarObjects 等，eqm5_ars408 依赖）
│   ├── diagnostic_updater/ # 诊断依赖库
│   ├── nebula_core/        # nebula 框架核心（雷达驱动依赖）
│   └── autoware_cmake/     # 构建基础设施
├── tools/
│   └── ins570d_diag/       # INS570D 频率诊断（双波特率抓包 + 5 类根因自动判定）
├── start_all_sensors.sh    # 一键启动全部传感器
└── install/ build/ log/    # colcon 产物（不应上传仓库）
```

## 环境要求

- 车机：NVIDIA Jetson (aarch64)，JetPack 6（`/opt/ros/humble` 已安装）
- 网口 `eno1` 配置为 `192.168.10.88/24`（与 4 台雷达同网段，雷达→主机 UDP 直连）
- SocketCAN `can0` 已拉起且 500 kbit/s（`ip -details link show can0` 查看）
- SocketCAN `can1`（毫米波 ARS408，接法/波特率上车实测，见包内 README）
- 串口 `/dev/ttysWK1` 可读写（INS570D）
- 相机启动脚本内部使用 `sudo`（拷贝解码库到 `/usr/lib`、设备节点授权），
  运行时可能需要输入一次密码

## 编译

```bash
# ROS 包（车机或 x86 humble 环境均可）
cd official_driver
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

# 相机驱动为厂家预编译 SDK，车机上已带 ros2_demo 可执行文件；
# 如需重编（仅 aarch64 车机）：
cd camera_drive/demo && ./build.sh 4    # 产出 demo/ros2_demo
```

编译前可先跑两个无 ROS 依赖的协议自检（可选）：

```bash
bash src/can_board_driver/selftest.sh    # 0x301/0x303 编码自测
bash src/eqm5_ins570d/selftest.sh        # INS 协议解析自测（136 项断言）
bash src/eqm5_ars408/selftest.sh         # ARS408 解码/CANET/消息换算自测
```

## 一键启动（推荐）

```bash
./start_all_sensors.sh                # 启动全部：相机 + 4 雷达 + INS + 底盘 CAN
./start_all_sensors.sh camera lidar   # 只启动指定组件（camera lidar ins can）
./start_all_sensors.sh status         # 查看运行状态
./start_all_sensors.sh stop           # 停止全部
./start_all_sensors.sh stop camera    # 停止指定组件
```

常用环境变量覆盖（均可不设，用默认值）：

```bash
CAMERA_MASK=223 ./start_all_sensors.sh          # 相机掩码，223 = 全部 7 路
INS_BAUD=230400 ./start_all_sensors.sh          # INS 波特率（默认 115200，见下文）
CAN_MODE=0 ./start_all_sensors.sh               # 底盘模式 0 自动驾驶 / 1 纵向标定 / 2 横向标定
LIDAR_ARGS="launch_hw:=false" ./start_all_sensors.sh  # 雷达附加 launch 参数
```

各组件日志写在 `sensor_logs/<组件名>.log`。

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

### 2. 环视相机 ×7（GMSL / TZTEK SDK）

```bash
cd camera_drive
./tztek_camera.sh ros2 223        # 223 = 0b11011111，全部 7 路相机（端口{0,1,2,3,4,6,7}，5 号槽空）
./tztek_camera.sh ros2 15 10      # 只取 0~3 号，且 ROS2 发布限 10 fps（采集不变）
./tztek_camera.sh -h              # 帮助及其它功能（demo/jpg/rtsp/show/init/parm…）
```

脚本会自动按 JetPack 版本装载解码库并初始化相机（`init`），无需单独初始化。
掩码 bitN 对应 GMSL 端口 N，本车端口为 {0,1,2,3,4,6,7}（7 路，5 号槽位空置），
全开为 223；掩码传空串则按 `cfg/hb_j5dev.json` 自动算全掩码。

```bash
ros2 topic list | grep compressed        # 确认话题出现
ros2 topic hz /sensing/camera/camera_01/image/compressed   # 期望 ~30 Hz
```

> 话题名以 `ros2 topic list` 实际输出为准：当前构建按
> `camera_drive/camera_drive_ros2_修改说明.md` 发布 Autoware 风格话题
> `/sensing/camera/camera_0N/image/compressed`（旧版固件为 `/cam<N>/compressed`），
> `camera_info`/内参定制亦见该文档。

### 3. 组合导航 INS570D（IMU + GNSS）

```bash
source install/setup.bash
ros2 launch eqm5_ins570d ins570d.launch.py                     # 默认 115200
ros2 launch eqm5_ins570d ins570d.launch.py baudrate:=230400    # 备选波特率
```

发布话题：

| 话题 | 类型 | 说明 |
|---|---|---|
| `/sensing/imu/imu_data` | `sensor_msgs/Imu` | ~150 Hz，FLU 轴系，RELIABLE QoS（对接畸变校正链） |
| `/sensing/gnss/fix` | `sensor_msgs/NavSatFix` | 经纬度/海拔/定位状态（固定解用 1e-8 高精度档） |
| `/sensing/gnss/heading_deg` | `std_msgs/Float64` | NED 罗盘航向，人工判读用 |
| `/sensing/imu/twist` | `geometry_msgs/TwistStamped` | NED→ENU 速度 |

```bash
ros2 topic hz /sensing/imu/imu_data        # 期望 ~150 Hz
ros2 topic echo /sensing/gnss/fix --once   # 检查经纬度/定位状态
```

> ⚠️ 波特率/帧率说明：本车预期 63B 帧@150Hz@115200，但既有参考链路按 230400 部署，
> 两档均已做成参数，**以抓包实测为准**（详见 `src/eqm5_ins570d/README.md`）。
> 上车一键诊断：`bash tools/ins570d_diag/run_diag.sh`（双波特率各抓 5 分钟，含
> NMEA 混发/串口丢包检测），随后 `python3 tools/ins570d_diag/summarize.py <结果目录>`
> 自动判根因（设备限频 / 线路饱和 / 波特率错位 / 串口丢字节 / 混发 NMEA 五选一）
> 并给出最终配置，结果回填 `tools/ins570d_diag/REPORT.md`。

### 4. 线控底盘 CAN（can_board_driver）

```bash
source install/setup.bash
ros2 launch can_board_driver can_board_driver.launch.py                # 自动驾驶模式
ros2 launch can_board_driver can_board_driver.launch.py control_mode:=1  # 纵向标定(不控横向)
```

- 解析 VCU1/VCU2/ABS1/ESC1/CDS1/BCM1/GW1（0x3Ax）反馈，10 Hz 发布 `/actuator`
- 订阅上位机 `/controllon`、`/controllat` 指令，10ms 周期发送 ACU 0x301/0x302/0x303
- 指令看门狗 500ms：超时未收到有效指令即释放执行器（No_Request）
- BCM1 MainSwitch==1 时进入自动模式

```bash
ros2 topic hz /actuator            # 期望 10 Hz 底盘反馈
ros2 topic echo /actuator --once   # 车速/档位/EPB 等
```

### 5. 毫米波雷达 ×2（Continental ARS408 前/后）

```bash
source install/setup.bash
ros2 launch eqm5_ars408 ars408.launch.py                 # 前+后两实例
ros2 launch eqm5_ars408 ars408.launch.py start_rear:=false  # 只启前向
CAN_IF=can1 bash src/eqm5_ars408/scripts/vehicle_test.sh    # 上车一键测试
```

每个实例同周期双发布（同一批目标的两种表达）：

| 话题 | 类型 | 内容 |
|---|---|---|
| `/sensing/radar/{front,rear}/sensorradar` | `radar_msgs_humble/Sensorradar` | 原厂表达（x=横向 y=纵向，rms 为档位索引），旧消费方/录包兼容 |
| `/sensing/radar/{front,rear}/radar_objects` | `autoware_sensing_msgs/RadarObjects` | **Autoware 表达**（x=前向 y=横向，协方差已换算，类别为 Autoware 枚举），直接接 `autoware_radar_objects_adapter` |
| `/sensing/radar/{front,rear}/radar_info` | `autoware_sensing_msgs/RadarInfo` | 启动发一次：可用类别、`absolute_dynamics=false`（相对动力学） |

```bash
ros2 topic hz /sensing/radar/front/radar_objects   # 期望 ≈17 Hz（ARS408 目标周期）
```

> ⚠️ 上车待确认（详见包内 README）：传输路径（`can1` 直连 / CANET UDP 桥 4001）
> 与波特率；雷达是否配置为输出目标列表 0x60A~0x60E（只发 cluster 收不到）；
> 前后两颗的 id_base（0x600/0x610）与总线归属；`radar_front/rear_link` 外参 TF。
> 协议解码层已做大陆官方 ars_40X 逐位交叉校验，selftest 不依赖硬件。

## 数据话题速查

| 话题 | 来源 | 频率 |
|---|---|---|
| `/sensing/lidar/{front,rear,left,right}/pointcloud_raw_ex` | Vanjee 雷达 | ~10 Hz ×4 |
| `/sensing/lidar/.../pointcloud_raw` | Vanjee 雷达（厂家格式） | ~10 Hz ×4 |
| `/sensing/imu/imu_data` | INS570D | ~150 Hz |
| `/sensing/gnss/fix` | INS570D | ~150 Hz |
| `/sensing/gnss/heading_deg` | INS570D | ~150 Hz |
| `/sensing/imu/twist` | INS570D | ~150 Hz |
| `cam<N>/compressed`（或 Autoware 风格，视构建） | GMSL 相机 ×7 | ~30 Hz |
| `/actuator` | 底盘 CAN 反馈 | 10 Hz |
| `/sensing/radar/{front,rear}/radar_objects` | ARS408 毫米波（autoware RadarObjects） | ~17 Hz ×2 |
| `/sensing/radar/{front,rear}/sensorradar` | ARS408 毫米波（原厂格式） | ~17 Hz ×2 |
| `/controllon` `/controllat`（订阅） | 上位机 | — |

## 常见问题

- **雷达无数据**：确认 `eno1` 为 `192.168.10.88/24`，`ping 192.168.10.20` 通；
  雷达为 UDP 直连主机端口，防火墙需放行 2001/3001/4001/5001。
- **CAN 无反馈**：`ip -details link show can0` 确认 `UP` 且 `bitrate 500000`；
  未拉起时 `sudo ip link set can0 up type can bitrate 500000`。
- **相机启动报权限错误**：`tztek_camera.sh` 需要 sudo（首次会提示输密码）；
  确认 `/dev/video*`、`/dev/ttyTHS*` 归 `nvidia` 用户所有。
- **INS 无数据**：确认串口 `/dev/ttysWK1` 存在；两个波特率（115200/230400）
  都试一次，节点日志每 5s 打一行帧统计可判断。
  
https://github.com/TeleYuhao/autoware_eqm5_driver.git
