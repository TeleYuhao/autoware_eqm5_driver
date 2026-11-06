# 厂家问卷草稿（授时方案 v2，2026-11-05 修订）

> 修订：并入公开资料核查（Vanjee PTP 背书 / PPS+NMEA 未确认）与手册精读结论。
> 收件人待填；答复回填到对应票 Comments。

## A. TZTEK（域控厂家）

| # | 问题 | 关联票 |
|---|---|---|
| A1 | 请提供飞书文档离线导出件：CPLD-TEST 工具用法（`HJRodIUpSoRhAKxcGWMcU68Yn7b`）与外部授时切换脚本 `510g_r3_0_external_time_service(_RS232).py` 本体（`OoVwd3iBJostxgxsaUJcanZfnVN`）。手册 p47/p57 的链接无内容，p57 "脚本文件如下：" 后缺失 | 09 |
| A2 | ~~串口归属确认~~ **已实测定案（2026-11-05）：GPRMC 在 `/dev/ttyTHS4`@9600，pps 走 `/dev/pps1`（nvpps+GPIO），手册 p60/p64 的 ttyTHS1 指引与实际不符。**剩余问题：① 请确认理解无误——ttyTHS1 仅作 cpld-test 配置口（115200）；② **请提供 cpld-test 完整参数说明文档**（`-t/-l/-b/-c/-f/-w/-o` 各子命令语义，特别是授时切换 `-t 3` 与触发配置 `-t4` 的区别）；③ 手册 p60/p64 的勘误何时随版本更新 | 07/09 |
| A3 | `/dev/pps1`（sysfs name `pps.-1`，virtual，mode 1151）的绑定关系：是否为 CPLD PPS 经某串口的 DCD/线路规程（pps-ldisc）进内核？绑定哪个 tty？ | 07 |
| A4 | 相机 SDK：`cpld_protocol_v1.h` 预留的 `TCpldV1TimeStampReq/Res`（触发时间戳查询/应答）如何启用——SDK 内部消费还是 demo 侧对接？请提供接口说明或示例代码 | 12 |
| A5 | CPLD 固件兼容性确认：实测固件版本 **Ve53 build 20220518**（`tztek-jetson-tool-cpld-get-info` 读出；deb 包版本 1.3），与工具 cpld-test-jx0 1.2 / internal-trigger-camera 1.1 / 授时切换命令（`-t 3`）是否兼容——手册仅写"需要配套固件"，无版本列表 | 09/12 |
| A6 | 手册 p16-18 中 H1 与 B3 均标注"外触发通道 C5"，是否笔误？正确映射应为？ | 12 |
| A7 | gPTP：域控对 gPTP（IEEE 802.1AS）grandmaster 的支持与推荐配置？实测 eno1 网卡带 PHC（ptp0）且支持 onestep-sync，linuxptp 由我方自装。社区公开有一份同平台参考配置（`ptp4l -i eth1 -H -m --step_threshold=1` + `phc2sys -s CLOCK_REALTIME -c <口> -w -E linreg -m -S 0.1`），请确认：官方推荐的 linuxptp 版本与 gPTP profile 配置文件（`-f`）内容，以及该参考是否可用作台架起步 | 11 |

## B. Vanjee（雷达厂家）

> 2026-11-06 已获官方手册（WLR-760A_V3.1 / WLR-750E V0.0.3）：PPS+NMEA 输入口经引脚表确认不存在，B 组问题已据此收窄——PTP 为唯一外部授时路径。

| # | 问题 | 关联票 |
|---|---|---|
| B1 | WLR-760A 航插引脚 2/3/5（标注"预留"）与 WLR-750E 引脚 2/3/5/6（标注 NC）是否存在未文档化的授时功能（如 GPS/PPS 输入）？760A 协议时钟源枚举含 `5:GPS` 但硬件无 GPS 引脚，该枚举是否可用？ | 11 |
| B2 | PTP 从时钟配置细节：支持的 profile（IEEE 802.1AS gPTP / L2 / UDP？）、默认 PTP 域号、需要下发什么配置开启 PTP 同步（还是默认 750E 时钟源 0x03 即自动同步）？ | 11 |
| B3 | WLR-760A 技术参数注释 4 定义了"PTP 时钟漂移"（主时钟锁定后失锁，从时钟恒温漂移），请提供该型号的失锁漂移数值与再锁定时长指标 | 11 |
| B4 | WLR-750E 状态上报包"时间同步状态"字段（字节 72）枚举仅列 0 未同步/1 NTP 已同步——PTP/gPTP 同步后该字段输出什么值？ | 11 |

**Vanjee 售后通道（750E 手册附录 E）：** lidar_service@wanji.net.cn / 010-59766766

---

**发送记录**：待填（日期/联系人/渠道）。
