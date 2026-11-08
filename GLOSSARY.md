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

**授时门**:
INS 主机钟步进/收敛判定，放行前不启动跟随主机钟的传感器（纯延迟语义，超时放行）。
_Avoid_: 时钟同步等待（与 PTP/NTP 混淆）
