# EQM5 车端传感器驱动

红旗 EQM5 自动驾驶改装车的传感器驱动集合（ROS 2 Humble，按 Autoware 规范发布到 `/sensing/...`）。

## 语言

**管道号（pipeid）**:
TZTEK SDK 配置 `hb_j5dev.json` 中 `port_N` 的 `N`，表示硬件采集端口编号。
_Avoid_: 通道号、端口号（与 socket 端口混淆）

**相机编号（camera_0N）**:
按占用的管道号升序排名得出的 1 基序号，用于话题名与 `frame_id`（管道号不连续时不等于 `pipeid + 1`，也不等于标定档案的 Camera 编号）。物理位置与标定档案对应已于 2026-11-24 实车核对，见 `src/eqm5_camera/README.md` 的相机身份表。
_Avoid_: camIdx（源码变量名）、pipeid+1 口径

**相机掩码**:
按 `2^管道号` 求和的整数位掩码，如 `223 = 0b11011111`，对应端口 `{0,1,2,3,4,6,7}`。

**空槽**:
本车 7 路配置之外的物理管道（当前 `port_5`），`hb_j5dev.json` 不建其键，掩码与发布均不包含它。

**采集帧率**:
相机硬件触发采集频率（配置项 `trig_fps`，当前为 30 Hz），不受软件发布限流影响。
_Avoid_: 裸说“帧率”

**发布帧率上限**:
`FrameGate` 软件限流后的话题发布上限（默认 10 fps），只丢发布帧不改采集频率。
_Avoid_: 限频、降频

**FrameGate**:
Bresenham 整数预算累加限流器，用于在发布端把相机输出频率压到 `fps_cap`。

**raw 链 / compressed 链**:
相机节点仅有的两条互斥图像发布路径（不含 H.264/H.265 视频流）：`raw` 链经硬件加速转换发布未压缩 `rgb8` `Image` 直喂感知，`compressed` 链经硬件 JPEG 编码发布 `CompressedImage` 供录包。

**RT 兜底守卫（rt_watchdog）**:
定期将相机进程内残余 `SCHED_RR`/`SCHED_FIFO` 线程降级为 `SCHED_OTHER` 的安全网机制，用于防范旧二进制或外部环境导致的实时调度继承饿死（现行 `libgeccam` 本身不自建 RT 线程）。
_Avoid_: 压制 SDK 内部 RT 线程

**订阅门控**:
仅在存在活跃订阅者（含跨进程 DDS 与同容器进程内订阅）时才执行可选点云重组或原始数据包拷贝的发布端按需开销拦截机制。
_Avoid_: 禁用话题、关闭话题

## 时基与授时

> 参数口径、开关默认值与演进详情见 `docs/ins570d-授时与时基统一方案.md`。

**授时（disciplining）**:
用权威时间源持续维持主机钟或传感器设备钟的过程：域控主机钟由 `gpsd`+PPS 驱动 `chrony` 锁定，激光雷达由域控 `eno1` PTP 同步。

**时源（time source）**:
绝对时间基准源；全车唯一权威时源为 INS570D 的 GNSS/GPS 时间（域控内置 ATGM332D 仅作台架过渡源）。

**时基（time base）**:
一组时间戳共用的时间尺度与时钟来源；现行全车以 UTC 为统一时间尺度。

**CPLD 枢纽**:
GEACX1 域控内置授时与触发器件，支持在 CPU / 内置 GPS / 外部惯导之间切换时源，向内核输出 PPS 与 GPRMC 并生成相机硬触发。

**PPS**:
秒脉冲信号；域控 CPLD 经专用 GPIO 与 `nvpps` 驱动接入 `/dev/pps1`（1 Hz），供 `chrony` 做微秒级相位参考。

**GPRMC**:
CPLD 在 PPS 上升沿后输出的 NMEA 时间/日期/状态语句（串口 `/dev/ttyTHS4`@9600），用于 `gpsd` 解析整秒时间并拦截室内 `2020-01-01` 无效日期。

**gpsd**:
读取 `/dev/ttyTHS4` GPRMC 与 `/dev/pps1` 并向 `chrony` 提供 SHM0 时间参考的守护进程。

**chrony**:
主机系统钟 `CLOCK_REALTIME` 的唯一调节服务，配置为仅使用 `GPSD`（SHM0）与 `PPS`（`/dev/pps1`）参考源。

**软件步进（sync_host_clock）**:
`ins570d_node` 直接调用 `clock_settime` 跳变校主机钟的 v1 遗留机制；现行生产编排已默认取消（`false`/`0`），仅保留作极端应急 fallback。

**授时门（timesync gate）**:
启动编排中位于 INS 与其余传感器之间的延时门控（超时自动放行，不阻塞出车），支持 `ins` 日志判据与 `chrony` 锁定判据。
_Avoid_: 时钟同步等待（与 PTP/NTP 协议混淆）

**打戳（stamp）**:
给传感器消息赋 `header.stamp`：INS 取协议 GPS 时间，Vanjee 四台（left/right/rear/front）取 PTP 同步后的包内设备采集时戳（front 12-04 翻转收口），相机取锚定 `CLOCK_REALTIME` 的 V4L2 捕获戳，毫米波与底盘 CAN 取主机 `now()`。

**use_sensor_time**:
Vanjee 激光雷达驱动的时间戳开关：`true` 使用包内第一点采集时刻（受 `timestamp_offset_sec` 换算与 `VANJEE_STAMP_SCALE_GATE_NS` 合理性门约束），`false` 使用主机收包时刻。

**CAMERA_STAMP_OFFSET_NS**:
相机时间戳常数平移环境变量；参数 `stamp_offset_ns` 为 `0` 时作为兼容回退读取。

**毒帧门 L1/L2/L3**:
INS 链路的串口损伤三层防护：L1 值域门与 L2 连续性门在协议层拒收坏帧，L3 跳变守卫在节点层拒收 >2s 正跳变。

**δ（gps_host_offset）**:
INS 链路统计输出的主机钟减 GPS 钟毫秒偏差，用于长期观测两钟同步健康度。
