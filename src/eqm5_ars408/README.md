# eqm5_ars408 — Continental ARS408 前向毫米波雷达驱动（ROS2 humble, C++17）

万集 ROS1 驱动 `drivers/radar_20231117/radar`（红旗项目，实车用过）的 ROS2 移植。
每个节点实例双发布（同一周期快照）：

- `/sensing/radar/front/sensorradar` — `radar_msgs_humble/Sensorradar`（原厂 PubMsg
  语义，x=横向 y=纵向，兼容既有消费方/录包）
- `/sensing/radar/front/radar_objects` — `autoware_sensing_msgs/RadarObjects`
  （ROS x 前 y 左，轴向交换/枚举映射见 `include/.../radar_objects_conversion.hpp`，
  供 autoware_radar_objects_adapter 直接消费）
- `/sensing/radar/front/radar_info` — `RadarInfo`（一次性，transient_local，
  `absolute_dynamics=false`；绝对速度换算由下游
  `autoware_radar_tracks_msgs_converter`（需 `/localization/kinematic_state`）做）

与 autoware_radar_objects_adapter 接线（每个雷达一个实例）：

```bash
ros2 launch autoware_radar_objects_adapter radar_objects_adapter.launch.xml \
  input_radar_objects:=/sensing/radar/front/radar_objects \
  input_radar_info:=/sensing/radar/front/radar_info \
  output_detections:=/perception/object_recognition/radar/front/detections \
  output_tracks:=/perception/object_recognition/radar/front/tracks
```

> ⚠ 编译依赖 `autoware_sensing_msgs`：本机在 autoware 容器内编译；
> **车机（裸 ROS humble）编译前需把 autoware_sensing_msgs 源码包放进同一工作空间**
> （消息包，随驱动一起发车端即可）。车端不做容器/docker 测试。

## 架构（与 eqm5_ultrasonic 同构，单包三模块）

```
can1 / udp://4001 ──► hw_interface（SocketCAN / CANET UDP，双传输同 ultrasonic）
                     decoder/    Ars408Decoder：0x60A-0x60E → 256 目标槽位
                     ros_wrapper/ Ars408Node：收包线程 → 周期完成 → 发布快照
```

- 传输：`interface` 参数 = `can1`（PDF：毫米波在 can1）或 `udp://4001`（2023 万集
  版接法：CANET 桥 13 字节/帧）。实测为准（find_uss.sh 的 ID 普查同样适用）。
- 协议：0x60A 数量帧=周期完成触发发布（发布上一周期累积目标，原厂语义）；
  0x60B 通用 / 0x60C 质量 / 0x60D 扩展 / 0x60E 区域位域。位表达式与原厂
  radarparser.cpp 逐项对应（含 x=横向、y=纵向的原厂命名互换，保持下游契约）。
- `id_base`：0x600（默认）或 0x610（同总线第二颗 ARS408；原厂三雷达按此分址）。
- **2026-10-15 交叉校验修正**（依据 `GSML_github/radar_ros` + `GSML_github/ars_40X`
  （大陆官方协议开源实现），详见 decoder.hpp 注释）：原厂万集版 7 处跨字节字段
  高位字节错位/误读保留位——0x60C 的 meas_state（嵌套位选择读进保留位，值 3/5
  被错报成 2/4）、dis_lat_rms、vrel_lat_rms、are_long_rms、orientation_angle_rms，
  0x60D 的 are_long、are_lat（高位与 Class/朝向字段重叠）。已按官方位域修正；
  0x60B 全部字段及其余 0x60C/0x60D 字段三方逐位一致，未改动。

## 已知 / 未知

**已知**：0x60A-0x60E 全信号布局（1:1 移植）；CANET 13 字节帧格式；原厂不发
0x200 雷达配置帧（ARS408 默认输出目标列表）。

**未知（上车确认）**：
- 本车毫米波实际走 can1 还是 CANET 桥、波特率（默认 500k）；
- 若收不到 0x60x：雷达可能被配置为只输出 cluster（0x601-0x609）——需向万集/
  大陆索取配置方法（发送 0x200 RadarConfiguration）；
- 车尾两颗 SRR308 **不在本驱动范围**（协议不同，原厂代码亦未含），材料待索取。

## 车机使用

```bash
colcon build --packages-select radar_msgs_humble eqm5_ars408
bash src/eqm5_ars408/selftest.sh                    # 无硬件自测（decoder 12 + udp 5 + conversion）
bash src/eqm5_ars408/scripts/vehicle_test.sh        # can1@500k 一键测试（前向）
CAN_IF=can1 BITRATE=250000 bash .../vehicle_test.sh # 换波特率
UDP_PORT=4001 bash .../vehicle_test.sh              # CANET 桥模式
```

launch 默认同时起前向 ARS408 与后向 SRR308 两个实例（同一驱动不同 `id_base`）：

```bash
ros2 launch eqm5_ars408 ars408.launch.py                 # 前+后
ros2 launch eqm5_ars408 ars408.launch.py start_rear:=false  # 只启前向
```

话题：
- `/sensing/radar/front/sensorradar`（前向，id_base 0x600）
- `/sensing/radar/rear/sensorradar`（后向 SRR308，id_base 0x610；协议与前向同一套
  目标列表，朝向由 sensor_kit TF（radar_rear_link yaw≈-175.5°）承担，驱动直发
  雷达自身系目标）。后向 CAN 口/ID 未实测前若收不到帧，改
  config/srr308_rear.yaml 的 interface/id_base。

## 文件清单

```
eqm5_ars408/
├── CMakeLists.txt / package.xml     # 依赖仅 rclcpp + radar_msgs_humble
├── config/ars408_front.yaml         # 前向：interface / id_base(0x600)
├── config/srr308_rear.yaml          # 后向 SRR308：id_base(0x610)，节点名 srr308_rear
├── launch/ars408.launch.py
├── include/eqm5_ars408/{decoder,hw_interface,ros_wrapper}/
├── src/{decoder,hw_interface,ros_wrapper}/ + main.cpp
├── test/decoder_test.cpp            # 12 组手算合成帧断言（含错位修正回归用例）
├── test/udp_parse_test.cpp          # CANET 帧解析 5 组（同 ultrasonic）
├── selftest.sh                      # g++ 直编运行，退出码即结果
└── scripts/vehicle_test.sh
```

注：hw_interface 四件套与 eqm5_ultrasonic 同源（2026-10-15 拷贝），改动需两边同步。
