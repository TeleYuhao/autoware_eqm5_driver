# eqm5_ins570d —— 导远 INS570D 组合导航 ROS2 驱动

EQM5 车端组合导航（导远 INS570D，接 `/dev/ttysWK1`，BDDB0B 私有二进制协议）的
rclcpp 驱动。协议解析核心无 ROS 依赖，可在车机上先于 colcon 单独自测；
ROS 壳只做 termios 裸串口 IO 与消息填充，不引第三方库。

- 参考实现（ROS1，协议逐字段平移来源）：`asensing_ros_driver/src/main.cpp`
- 协议表：`asensing_ros_driver/INS5711DAA_BDDB0B.md`（88 字节版，63 字节为其前缀截断）
- 字段语义：`asensing_ros_driver/msg/InsData.msg`

## 目录

```
eqm5_ins570d/
├── include/eqm5_ins570d/ins570d_protocol.h   # 协议核心（纯 C++17，无 ROS）
├── src/ins570d_protocol.cpp
├── src/ins570d_node.cpp                      # ROS 壳：termios + 四话题发布 + 重连
├── test/selftest.cpp                         # 协议核心自测（合成帧 + 全字段断言）
├── selftest.sh                               # g++ 直接编译运行，退出码即结果
├── tools/capture_verify.py                   # 串口抓包校验（live / --offline）
├── tools/pty_loopback_test.py                # 无硬件全链路验证（PTY 虚拟串口）
└── launch/ins570d.launch.py
```

## 协议摘要

- 帧头 `BD DB 0B`，小端，整帧 XOR 校验（末字节 = 前 N-1 字节异或）
- 两种帧长：**63 字节**（到 offset 62 截断）与 **88 字节**（全字段）
- 设备轴系：X 前、Y 右、Z 下；航向 NED（北偏东顺时针为正）

| 偏移 | 字段 | 缩放 |
|---|---|---|
| 3/5/7 | roll/pitch/yaw (I16) | ×360/32768，deg |
| 9~14 | 角速度 (I16×3) | ×300/32768，deg/s |
| 15~20 | 含重力加速度 (I16×3) | ×12/32768 G → ×9.7883105 m/s² |
| 21/25/29 | 纬度/经度 (I32)、高度 (I32) | ×1e-7 deg、×1e-3 m |
| 33~38 | N/E/D 速度 (I16×3) | ×100/32768，m/s |
| 39 | INS 状态位 | bit0~3 = 位置/速度/姿态/航向初始化 |
| 46~51+56 | 轮询数据 Data1~3 + Type | 时分复用：0 定位精度、1 测速精度、2 姿态精度（均 exp(Data/100)）、22 温度、32 GPS 状态（Data1 差分定位/Data2 星数/Data3 差分定向）、33 轮速 |
| 52~55 / 58~61 | GPS 周内毫秒 (U32) / GPS 周 (U32) | ×0.00025 s |
| 63~78 | 高精度纬度/经度 (I64) | ×1e-8 deg（仅 88B 帧） |
| 80~85 | 去重力加速度 (I16×3) | ×12/32768 G（仅 88B 帧，**已解码未发布**） |

差分定位状态（Type=32 Data1）：16 单点 / 17 伪距差分 / 18 SBAS / 32~34 浮点解 /
**48/49/50 固定解（高精度档，用 1e-8 位置）**。

### 与 ROS1 参考实现的一处刻意差异（63/88 判定）

参考实现在缓冲只有 [63,88) 字节时会立即按 63 字节帧判定。但协议表写着 88B 帧
offset 62 是"XOR(0~61)"的局部校验位——若属实，未收全的 88B 帧前 63 字节必然
通过 63B 校验，会被误判。本驱动改为**等凑满 88 字节再判定**（63B 帧多缓冲
≤25 字节 ≈ 115200 波特下 2ms），对两种实机行为都正确；抓包/自测的流尾部用
`Parser::flush()` 兜底。明天抓包如发现实机 63/88 判定异常，先看这里。

## 波特率矛盾与明天验证流程

背景：本车预期 **63B@150Hz@115200**（63×150×10 = 94.5 kbit/s，占 115200 线路
82%；88B@150Hz 需 132 kbit/s，必须 230400）——但 eqm5 既有参考 launch 写
**230400**。两个波特率均已做成参数，以抓包实测为准。
**2026-10-13 / 11-04 两次抓包实测口径：实机为 88B@100Hz@115200**（tow 步进
每帧整 40 tick=10ms，带宽占用 ~78%），上述 150Hz 预期作废；帧率判读以 tow
步进为准，勿按字节数÷波特率估（统计口径见 tools/capture_verify.py 的局限）。

上车流程（按序）：

```bash
# 0. 编译前先跑协议自测（不依赖 ROS，车机 g++ 即可）
cd <本包目录> && bash selftest.sh          # 退出码 0 = 断言全过（2026-12-02 实测 183 项；旧文 136 过时）

# 1. 两个波特率各抓 5 分钟原始数据
python3 tools/capture_verify.py --port /dev/ttysWK1 --baud 115200 --seconds 300
python3 tools/capture_verify.py --port /dev/ttysWK1 --baud 230400 --seconds 300
#    看输出：XOR 通过率应 ~100%，帧率应 ~150Hz，带宽占用 <100%，
#    "两档均失败"应接近 0（多 = 误码/波特率错）。正确的波特率下帧率才有意义；
#    错误波特率下通常一帧都找不到（符号率不匹配 → 字节全是错的）。

# 1.5 离线数值级分析（异常值定位：字段分布/GPS 时间/跳变/毒帧门口径复核；
#      退出码 2 = 存在 L1 口径异常帧，即驱动会拒收的毒帧）
python3 tools/analyze_values.py ins570d_capture_*.bin

# 2. （可选，设备没到位时验证整条链路）PTY 全链路测试
python3 tools/pty_loopback_test.py

# 3. 编译 + 启动（baud 按第 1 步结论改）
cd <工作空间根> && colcon build --packages-select eqm5_ins570d
source install/setup.bash
ros2 launch eqm5_ins570d ins570d.launch.py baudrate:=115200
ros2 topic hz /sensing/imu/imu_data        # 期望 ~150Hz
ros2 topic echo /sensing/gnss/fix --once   # 检查经纬度/状态
```

## 车机编译命令

JP5 车机（Autoware humble 环境，GCC9）：

```bash
# 在 autoware 环境（容器或 source 过的环境）里：
source /opt/ros/humble/setup.bash
# （旧版曾需 autoware_sensing_msgs；现已移除该依赖，任何裸 humble 可编译。# 略）例如：
# source /opt/autoware/setup.bash   （或车机上的对应路径 / overlay）
cd <工作空间根，即本包的上级 src/ 所在目录>
colcon build --packages-select eqm5_ins570d
source install/setup.bash
```

依赖：rclcpp / sensor_msgs / geometry_msgs / std_msgs（无 autoware 依赖，JP5 车机裸 humble 可编译），
构建系统 ament_cmake，C++17（GCC9 子集，未用任何 C++20 特性）。已在
ROS2 humble 环境下完整编译并跑通 PTY 全链路测试。

## QoS 说明（为什么 Imu 不用 SensorDataQoS）

车端镜像 `my-autoware:humble-fixed` 里，点云畸变校正组件（eqm5_sensor_kit_launch
的 nebula_node_container.launch.py 拉起 `DistortionCorrectorComponent`，
remap `~/input/imu -> /sensing/imu/imu_data`、`use_imu: true`）实测订阅 QoS 为
**RELIABLE / KEEP_LAST(100) / VOLATILE**。DDS 规则：BEST_EFFORT 发布 × RELIABLE
订阅是不兼容对——若驱动按传感器惯例用 SensorDataQoS 发布，IMU 数据将**完全不
流入**畸变校正链，只在组件日志里留一条易被淹没的 incompatible-QoS 告警。
故本驱动 Imu 发布取 RELIABLE/KEEP_LAST(100)：对 RELIABLE 订阅（畸变校正）与
BEST_EFFORT 订阅（其他传感器链组件）均兼容（RELIABLE 发布可被降档消费）。

复现实测的命令（容器内）：

```bash
# 用与车端一致的 remap/参数拉起组件（本仓库 tmp_offline_test/dc_standalone.launch.py
# 为其最小复刻），然后：
ros2 topic info -v /sensing/imu/imu_data
#   Endpoint type: SUBSCRIPTION
#   Reliability: RELIABLE   History (Depth): KEEP_LAST (100)   Durability: VOLATILE
```

`tools/pty_loopback_test.py` 的主 IMU 订阅即按此 QoS 镜像，发布端若退回
BEST_EFFORT 测试会直接失败（收不到任何消息）。

## 话题与参数

| 话题（launch 重映射后） | 类型 | QoS | 内容 |
|---|---|---|---|
| `/sensing/imu/imu_data` | sensor_msgs/Imu | **RELIABLE / KEEP_LAST(100)**（原因见下「QoS 说明」） | FLU（REP-103）：姿态四元数、角速度、含重力线加速度（×9.7883105）；姿态协方差 = Type2 姿态标准差²，角速度/加计协方差填 -1（协议无此精度字段） |
| `/sensing/gnss/fix` | sensor_msgs/NavSatFix | 默认 | status 按差分状态映射（16→FIX，18→SBAS，17/32/33/34/48/49/50→GBAS）；**48/49/50 + 88B 帧用 1e-8 高精度经纬度**，否则 1e-7；位置协方差 = Type0 标准差² |
| `/sensing/gnss/heading_deg` | std_msgs/Float64 | 默认 | NED 罗盘航向（北偏东顺时针 [0,360)°），由 ENU 航向 wrap(90°−enu_yaw) 换算，上车人工判读用。**Autoware 集成**：JP6.2 接 gnss_poser 时在此加回 GnssInsOrientationStamped 发布器（rmse=Type2 标准差 rad，ENU 四元数同 Imu.orientation），约 20 行，见源文件头注释 |
| `/sensing/imu/twist` | geometry_msgs/TwistStamped | 默认 | NED→ENU 速度（东→x、北→y、天→z），`publish_twist` 参数开关，默认开 |

参数（节点 `ins570d`，命名空间 `/ins570d`）：

| 参数 | 默认 | 说明 |
|---|---|---|
| `serial_port` | `/dev/ttysWK1` | 串口设备 |
| `baudrate` | `115200` | 支持 9600~921600 常用档；**明天确认后 115200/230400 二选一** |
| `frame_id` | `base_link` | 消息 header.frame_id |
| `publish_twist` | `true` | 是否发布 TwistStamped |
| `use_gps_time` | `true` | header.stamp 用帧内协议 GPS 时间（见「时间戳」）；关掉回退主机时间 |
| `sync_host_clock` | `false` | 授时：用 GPS 时间步进校主机钟（需 root/CAP_SYS_TIME；见 docs/ins570d-授时与时基统一方案.md）。**生产编排默认不下发，仅应急**（2026-12-02 票 07 步 1：chrony 为系统钟唯一调节者，ADR-0004 第 4 条；开启须保授时门并先停其余传感器防跨步进） |
| `sync_step_threshold_ms` | `200` | 步进阈值 ms：偏差超此值才步进 |

串口：8N1、无流控、100ms 读超时；断线自动重连（指数退避 0.5s×2 封顶 5s），
重连后 `tcflush` 清掉积压数据重新同步。节点每 5s 打一行链路统计
（fps / 63B 与 88B 计数 / XOR 失败数 / 毒帧门拦截数 implausible 及原因 /
GPS 打戳回退次数 gps_stamp_fallback / 戳跳变拒绝数 stamp_jump_reject /
主机钟-GPS 钟偏差 gps_host_offset / 授时步进次数 sync_steps）；
毒帧门有拦截时另打 WARN（5s 节流），持续增长说明链路质量劣化。

## 毒帧门（链路损伤防护，2026-11-04 实车回归）

串口链路偶发字节损伤会产生**整帧 XOR 仍通过**的毒帧（塌缩/插入的字节恰为
0x00，不参与异或）。2026-11-04 抓包实证：29848 帧中 2 帧中毒，发布出
alt=1,493,235 m、高精度纬度=-21.6 亿 deg、week=327793——后者打穿授时步进
可把主机钟带飞 ~6300 年（见 `.scratch/ins-poison-frames/`）。防护三层：

- **L1 值域门**（协议层 `Parser`）：week∈[2400,4000]、|经纬度/高精度经纬度|≤90/180、
  |高度|≤10000 m。姿态/角速度/加计/速度是 i16 缩放，数值天然有界不会爆表。
- **L2 连续性门**（协议层）：与上一 accepted 帧比物理不可能的单帧跳变
  （位置 100 m / 高度 10 m / 速度 20 m/s / 航向 30°，均对应数百 g 量级）。
  tow 差超 30 s 视为流断开豁免一次；拒帧后解除武装、下一帧无条件接受（自愈）。
- **L3 戳跳变守卫**（节点层）：GPS 时间相对上一采信值正跳 >2s 不采信——
  不打戳、不抬高 last_stamp（防后续帧永久回退主机时间）、不触发授时步进。

拒帧不产出、单独计数（`implausible_count`/`last_reject_reason`，selftest
T10~T13 用真实毒帧字节做回归 fixture）。门拦截的是**坏数据**，不解决链路本身
——若 implausible 持续增长，按工单里的排查清单检查线缆/屏蔽/接地/接口。

## 时间戳

**默认所有消息 `header.stamp` = 帧内协议 GPS 时间**（GPS 周 + 周内秒，0.25ms
分辨率；`gps_week_tow_to_unix_nanos` 转 Unix 纳秒，固定扣当前跳秒 18s）。
帧的采样时刻来自设备本身，与串口传输、批读（VTIME=100ms）、解析延迟完全无关
——此前用主机时间打戳时实测帧间隔 dt std 7.4ms / max 165ms（4 m/s 车速下
10ms ≈ 4cm 沿向误差），畸变校正与 IMU 融合直接吃进这些抖动。

回退规则（计数在链路统计 `gps_stamp_fallback` 可见，正常流上应恒为 0）：

- GPS 时间无效（`gps_time_valid()`：周 ≤2400 或周内秒 = 0，冷启动/未定位）；
- 时间倒退（相对上一帧已发时间戳），此时为保序回退 `now()`；
- 正向跳变 >2s（L3 戳跳变守卫，计数 `stamp_jump_reject`）：10ms 帧距下物理
  不可能，判定为漏网损伤帧，不采信且不触发授时步进（见「毒帧门」）。

`use_gps_time:=false` 可整体退回旧行为（主机 `now()`）。

链路统计中的 `gps_host_offset`（主机钟 − GPS 钟，+ = 主机快）常年可见两钟
偏差；`sync_host_clock:=true`（需 root）时偏差超过 `sync_step_threshold_ms`
（默认 200ms）即以 GPS 时间步进校主机钟，使雷达/相机等主机时基传感器与
GPS 时基合并（注：2026-12-02 票 07 步 4 起 left/right/rear 三台雷达已切
设备采集时戳、不再走主机时基，front 仍收包戳待其自身证据——步进兜的是
相机/CAN 等仍走主机钟的链路）。**2026-12-02 票 07 步 1 起生产编排默认不下发步进**（eqm5_all
编排默认 `ins_sync_host_clock:=false`、`INS_SYNC_HOST_CLOCK` 默认 0；δ 测量
照常每 5s 输出，授时归 v2 硬链 chrony，ADR-0004 第 4 条）——步进仅作应急
恢复路径（保授时门，先停其余传感器防跨步进）。完整上车流程见
`docs/ins570d-授时与时基统一方案.md`。

## 已知限制

1. **帧长歧义的固有概率**：整帧 XOR 只有 8 位，缓冲 ≥88 时先试 88 再试 63，
   理论上存在 1/256 量级的错判概率（参考实现同款行为，实测影响可忽略）。
2. **[63,88) 等待策略**（见上"刻意差异"）：63B 帧发布额外延迟 ≤2ms；
   若设备以极低频率（<10Hz）只发 63B 帧，末帧可能等到下一帧数据才发布。
3. **轮询字段是缓存语义**：Type 0/1/2/22/32/33 约 6 帧一轮询（@150Hz ≈ 40ms），
   协方差/差分状态是最近一次收到的值，不是当前帧的。
4. **角速度/线加速度协方差**：协议无陀螺/加计精度字段，按 Imu.msg 约定填 -1。
5. **Twist 的 frame 语义**：GNSS 速度是导航系（NED→ENU）速度，`frame_id` 只是
   沿用参数配置，并非该刚体系下的速度；下游用于绝对速度参考时需知晓。
6. **去重力加速度已解码未发布**（88B 帧 offset 80~85），需要时加话题即可。
7. **海拔用标准精度**（1e-3 m）：协议高精度档只有经纬度，无高精度高度。
8. **~~GPS 时间未使用~~（2026-10-26 起默认使用）**：见「时间戳」；回退条件同上。
9. 温度/星数/轮速状态已解码（`InsFrame` 轮询字段），当前未单独发布话题。
10. JP5 上首编译未做（本机为 x86 + humble 容器验证；代码限 GCC9/C++17 子集，
    未用 C++20 特性，预期无编译问题，以车机实测为准）。
11. **水平加速度通道不响应车体动力学（2026-10-26 录包数据实测）**：acc_x 与
    GNSS 测得前向加速度相关系数 ≈ -0.01（2s 低通 + 滞后扫描无峰），动态范围
    ±0.76 m/s²（期望 ±2+）；静态重力 z = 9.80 m/s² 精确、姿态/陀螺/位置均正常。
    解析偏移/刻度与协议表逐项一致，尚不能切分"设备固件/配置滤除"vs"实机协议
    差异"。**上车排查步骤**：`python3 tools/capture_verify.py --port /dev/ttysWK1
    --baud 115200 --seconds 60 --verbose` 落原始字节，做一次已知加减速动作后
    离线看 bytes 15/17/19 是否变化——有变化→解析或协议表问题；无变化→
    INS570D 配置/固件问题，找导远/供应商。
    下游规避（建图侧已生效）：SLAM 关闭平移 deskew、IMU 噪声按 Allan 标定。
12. **姿态链路实测健康（2026-10-26，修正早前"四元数镜像"误判）**：quat yaw −
    GNSS 航迹向中位 0.0°（p90 ±0.7°）；1s 窗积分陀螺 vs 四元数航向 corr=1.000、
    斜率 1.008；roll +0.62°±0.47° / pitch −0.12°±0.25°。`to_flu_rpy` 欧拉规则经
    1000 组随机姿态数值验证为精确相似变换。下游可放心使用 orientation。
