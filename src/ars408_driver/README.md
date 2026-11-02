# ars408_driver — Continental ARS408 前/后毫米波雷达（ROS2 Humble，官方驱动）

Continental ARS408-21 官方开源驱动的 vendored 拷贝：来自 tier4/ars408_driver
（fork 自 Perception Engine [pe-drivers/ars408_ros](https://gitlab.com/perceptionengine/pe-drivers/ars408_ros)，
Apache-2.0）。2026-10-29 引入，替换自研的 `eqm5_ars408`（万集 ROS1 移植版，
已删除，见 git 历史）。

上游架构：SocketCAN 由 `ros2_socketcan` 收成 `can_msgs/Frame` 话题，本驱动只做
解析与发布——CAN 采集与协议解析解耦，前后两颗雷达共用一路 CAN 原始话题。

- 输入：`~/input/frame`（`can_msgs/Frame`，EQM5 launch 重映射到
  `/sensing/radar/can_raw`）
- 输出：`~/output/objects`（`radar_msgs/RadarTracks`，默认开），
  `~/output/scan`（`radar_msgs/RadarScan`，默认关）

## EQM5 话题（ars408.launch.py）

| 话题 | 类型 | 说明 |
|---|---|---|
| `/sensing/radar/can_raw` | `can_msgs/Frame` | ros2_socketcan 接收端（can1）原始帧，前后共用 |
| `/sensing/radar/front/objects` | `radar_msgs/RadarTracks` | 前向（id_base 0x600），frame `radar_front_link` |
| `/sensing/radar/rear/objects` | `radar_msgs/RadarTracks` | 后向（id_base 0x610），frame `radar_rear_link` |

Autoware 下游接线（目标列表经 `radar_tracks_msgs_converter` 换绝对速度，
需 `/localization/kinematic_state`）：

```bash
ros2 launch autoware_radar_tracks_msgs_converter radar_tracks_msgs_converter.launch.xml \
  input_radar_tracks:=/sensing/radar/front/objects \
  output_radar_tracks:=/perception/object_recognition/radar/front/tracks
```

```bash
ros2 launch pe_ars408_ros ars408.launch.py                  # 前+后（默认 can1）
ros2 launch pe_ars408_ros ars408.launch.py start_rear:=false   # 只启前向
CAN_IF=can1 bash src/ars408_driver/scripts/vehicle_test.sh  # 上车一键测试
bash src/ars408_driver/selftest.sh                          # 无 ROS 自测（合成帧断言）
```

依赖（Humle 系统包，车机需安装）：

```bash
sudo apt install ros-humble-ros2-socketcan ros-humble-can-msgs \
  ros-humble-radar-msgs ros-humble-unique-identifier-msgs
```

## 与上游（tier4 拷贝版）的差异——本地改动清单

全部在 `src/ars408_driver.cpp` / 头文件有注释标记，其余逐行与拷贝版一致：

1. **解析器去 ROS**：删掉未使用的 `#include <rclcpp/rclcpp.hpp>`，
   解析库保持无 ROS 依赖（selftest.sh 可脱离 colcon 编译，同 ins570d 约定）；
   `ars408_object.hpp` 补 `<sstream>`（ToString 用，上游靠传递包含）。
2. **id_base 分址**（`SetCanIdBase` / 节点参数 `id_base`）：上游固定
   0x60A-0x60E 只支持单雷达；本车前后两颗同挂 can1，按万集约定
   目标帧 = base+0xA..0xE（前 0x600 / 后 0x610）。0x201 RadarState 不偏移
   （同总线两颗共用，只读配置回显）。
3. **修复 0x60A 数量帧解析缺失**：拷贝版 `OBJ_STATUS` 分支的
   `ParseObject0_Status` 调用被注释，`NumberOfObjects` 恒 0，发布判据失效。
   已恢复，并改为"先按旧周期状态判 ready/发布，再解析新数量帧"（先解析的话
   相邻两周期目标数不同会把上一整周期误判不完整而丢弃）。
4. **DLC 容差**：上游按手册严格 `==`（0x60A=4、0x60C=7 字节）；实车雷达/网关
   常填充到 8 字节，放宽为 `>=`（只读规范内字节，语义不变）。
5. **完整性判据补 else**：上游"已收目标数 != 数量帧声明数"时 ready 仍为 true；
   补上后周期内丢帧该周期不发布（下周期数量帧清空重来）。
6. **未初始化成员补零**：`valid_radar_state_` / 计数器 / `Obj_0_Status` 字段
   上游未初始化（首个状态帧前行为不确定）；并新增 `objects_status_valid_` 门控
   ——首个数量帧前不存在"上一完整周期"，不发空帧。
7. 节点参数 `id_base`（只允许 0x600/0x610）；C++14→17；CMake 安装 `config/`；
   新增 EQM5 文件：`launch/ars408.launch.py`、`config/ars408_{front,rear}.yaml`、
   `test/ars408_parser_test.cpp`、`selftest.sh`、`scripts/vehicle_test.sh`、本 README。

## 上车排查

- **candump 有 0x60x/0x61x 但话题无数据**：官方解析器要求先收到 0x201
  RadarState 才发布（测量模式下雷达周期广播）。确认 `candump can1` 有 0x201。
- **只收到 0x601-0x609（cluster）**：雷达被配置为 cluster 输出，需发 0x200
  切回 object 输出（首次配置，掉电保持需 StoreInNVM）：
  `cansend can1 200#F8000000089C0000`（全部目标+扩展属性，上游 README 同款）。
- 周期速率参考旧驱动实测：~13.5 Hz ×2（2026-10-22）。

## 与旧驱动（eqm5_ars408，已删）的差异

- 消息契约变化：`radar_msgs_humble/Sensorradar` + `autoware_sensing_msgs/
  RadarObjects`/`RadarInfo` 三话题 → `radar_msgs/RadarTracks` 单话题
  （`/sensing/radar/*/objects`）。录包脚本、授时报告工具（timesync_report.py）
  已同步更新；旧录包含义不受影响（工具对 `*/radar_objects` 旧包仍兼容）。
- 传输层变化：不再内置 CANET UDP 桥（2023 万集接法）。现走
  ros2_socketcan；如日后确认要走 CANET 桥，补一个 UDP→`/sensing/radar/
  can_raw` 的小桥接节点即可复用解析器。
- 不再发布的字段：rms 档位、meas_state、0x60E 区域位域（官方 RadarTrack
  表达本就不含；`radar_msgs_humble` 消息包保留在仓库供旧包回放）。
