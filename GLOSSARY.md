# EQM5 车端传感器驱动

红旗 EQM5 自动驾驶改装车的传感器驱动集合（ROS 2 Humble，按 Autoware 规范发布到 `/sensing/...`）。

## 语言

**管道号（pipeid）**:
TZTEK SDK 配置 `hb_j5dev.json` 中 `port_N` 的 N，硬件采集端口编号。
_Avoid_: 通道号、端口号（与 socket 端口混淆）

**相机编号（camera_0N）**:
按占用的管道号升序排名得出的 1 基序号，只用于话题名与 frame_id；管道号不连续时**不等于** pipeid+1。编号口径已由上车清单票③定版（权威 = `hb_j5dev.json` port 表）；物理安装对应仍须出图实景终验。
_Avoid_: camIdx（那是源码变量名）、pipeid+1 口径

**相机掩码**:
按 2^管道号 求和的整数位掩码，如 223 = 0b11011111 = 端口 {0,1,2,3,4,6,7}。

**空槽**:
本车 7 路配置外的管道（当前 port_5）；权威配置 `hb_j5dev.json` 不建其 port 键，掩码与发布都不含它。

**采集帧率**:
硬件触发帧率（配置 `trig_fps`），软件限流改变不了它。
_Avoid_: 裸说"帧率"（歧义）

**发布帧率上限**:
FrameGate 软件限流后的发布频率上限，只丢帧不改采集。
_Avoid_: 限频、降频

**FrameGate**:
Bresenham 整数预算累加限流器，用于压发布帧率到上限。

**raw 链 / compressed 链**:
两条发布路径：raw 链发 rgb8 未压缩 `sensor_msgs/Image`，compressed 链经硬件 JPEG 编码发 `CompressedImage`。

## 时基与授时

> 时基权威文档：`docs/ins570d-授时与时基统一方案.md`（§7 = v2 目标架构）。

**授时（time service / disciplining）**:
用外部时源持续校准主机钟或其他设备钟的行为。v1 = 软件步进；v2 = CPLD PPS 硬授时。

**时源（time source）**:
绝对时间来源。车上唯一权威时源 = INS570D 的协议 GPS 时间；域控内置 GPS 芯片（ATGM332D）仅台架调试用。

**时基（time base）**:
一组时间戳共用的钟。全车时基继承链见方案文档 §6.1/§7.1。

**CPLD 枢纽**:
GEACX1 域控内置的授时/触发器件（Spartan6 LX16）。时源三选一（CPU/内置 GPS/外部惯导），对内授 CPU，对外输出 PPS+GPRMC，并生成 GMSL 相机硬触发 + 锁存触发时间戳（10ns 级）。

**PPS**:
秒脉冲（脉宽 100ms/周期 1s）。设备：`/dev/pps*`；其中 pps1（`pps.-1`）疑似 CPLD PPS 经串口线路规程进内核（票 07 确认）。

**GPRMC**:
NMEA 建议语句，含日期/时间/定位状态。CPLD 在 PPS 上升沿后 250ms 发出。状态位 V = 定位无效（配合时间戳缺失 → CPLD 每秒自加）。

**gpsd**:
从串口读 GPRMC、从 pps 设备吃 PPS，向 chrony 供给 refclock 的守护进程。2026-11-05 时未装机（票 07）。

**chrony**:
主机钟维持服务。v2 反转：删公网 NTP 源，改 GPSD+PPS refclock 单源（D2）。

**软件步进（sync_host_clock）**:
INS 节点直接 `clock_settime` 校主机钟，200ms 阈值。v1 主路径；v2 默认关、留作 fallback（`INS_SYNC_HOST_CLOCK=1` 手动回开）。**2026-12-02 票 07 步 1 起，启动链默认不下发已落地**（bringup 编排 `ins_sync_host_clock` 默认 false、`INS_SYNC_HOST_CLOCK` 默认 0，启动顺序沙箱断言已翻转；本仓票 10 同步退为 fallback）——步进代码保留为应急恢复路径，开启须保授时门并先停其余传感器防跨步进。

**授时门（timesync gate）**:
一键启动的阻塞点——INS 最先起，门放行后其余组件才起（纯延迟语义，超时放行）。v1 判据 = ins.log δ 收敛（2026-12-02 票 07 步 1 起 INS 默认不下发步进，收敛判据不依赖步进行）；v2 = chrony 锁定（票 08）；判据切换 `TIMESYNC_GATE_SOURCE=chrony`（门脚本自读，不经 launch）。回滚 = launch 参数 `gate_timeout_s:=0`。
_Avoid_: 时钟同步等待（与 PTP/NTP 混淆）

**打戳（stamp）**:
给消息/点云/图像赋时间戳。lidar 现行生产语义：left/right/rear 三台已于 2026-12-02 经用户授权切为设备采集时戳（`use_sensor_time: true`，不配置 offset，票 07 步 4；GM utc_offset 0 下雷达原生输出 UTC），front 仍 = UDP 收包时刻主机钟（false；疑似故障、未上电、无自身证据，恢复后先只读核对其 utc_offset 再单独翻转）；包内设备时间语义 = 设备采集时刻——周期内第一个点的测距产生时刻，输出时间尺度 = 线上时间 + GM Announce 声明的 utc_offset：GM 声明 0（2026-12-02 14:10 起）时原生即 UTC，驱动不换算；760A 设备侧「UTC偏移值」须保持 0（=37 会反向偏 −37s；rear 已核为 0，front 翻转前须先只读核对，票 07）；仅当 GM 声明回到 37 时才需驱动 −37.0s 换算；相机 = SDK 回调 timespec（"SDK 软件打戳"，非主机 now()）；INS = GPS 时间（`use_gps_time`）；毫米波/CAN = 发布 now()。

**use_sensor_time**:
Vanjee 驱动唯一时间开关——true 用雷达包内设备时间，false 用主机收包时刻。**现行：left/right/rear 三台已切（2026-12-02 用户授权翻转，票 07 步 4，true，不配置 offset（GM utc_offset 0 下雷达原生输出 UTC）），front 仍 false 待其自身证据**；配套代码能力 2026-12-02 已落地（票 07 步 2）：`decoder.timestamp_offset_sec` 可用（默认 0.0，仅 true 分支生效，PTP/TAI→UTC 时间尺度换算非拟合补偿），仅当 GM Announce 声明的 utc_offset 回到 37（雷达整体偏 +37s，合理性门报 ERROR）时才取 -37.0；metadata 带 clock_source，wrapper 对 clock_source≠3 按 5s 节流告警（true 时 ERROR / false 时 WARN）。**时间尺度合理性门（2026-12-02 加固）**：use_sensor_time=true 时换算后帧时戳与主机钟相差超过 5 秒即 5s 节流 ERROR（常量 `VANJEE_STAMP_SCALE_GATE_NS`，两版 wrapper 共用，grep "time scale gate" 排障；只报不纠正、不回退、不丢帧）。切换前提 = 雷达 PTP 从时钟锁定，**判据 = 读包内时钟源字段**（`clock_source = packet[39]`，760A 锁定后 3=PTP/4=gPTP，750E 默认 3）+ `run_probe.sh` 复核。包内时间戳语义 = 周期内第一个点的测距产生时刻（Unix epoch 秒+纳秒，760A V3.1/750E V0.0.3 协议）。回滚 = 三份已切 yaml 改回 false 并删 offset 行，重启驱动即生效（symlink-install）。

**CAMERA_STAMP_OFFSET_NS**:
相机戳整体平移（常数补偿，票 03）：launch 参数 `stamp_offset_ns`，0 时回退环境变量 `CAMERA_STAMP_OFFSET_NS`。若启用 CPLD 触发时间戳（票 12）须重标定。

**毒帧门 L1/L2/L3**:
INS 链路防毒帧三层——L1 协议值域门、L2 连续性门（协议层），L3 节点层跳变守卫。v2 下 L3 转为护 fallback 路径。

**δ（gps_host_offset）**:
主机钟 − GPS 钟的毫秒偏差，链路统计每 5s 输出，收敛/健康指标。

**D1/D2/D3**:
v1 遗留决策项。D1 雷达时钟源判定（票 02/11）；D2 chrony 处置（v2 已反转为 GPSD+PPS 单源）；D3 setcap CAP_SYS_TIME（v2 降级为 fallback 专属）。
