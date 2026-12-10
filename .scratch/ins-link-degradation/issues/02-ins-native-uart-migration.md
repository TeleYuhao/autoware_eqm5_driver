# 02: INS570D 二进制口迁移至 Jetson 原生 UART（ttyTHS0）——彻底摆脱 WK2124 SPI 劣化路径

**What to fix:** 票 01 实车定案：INS570D 100Hz 二进制流经 WK2124(SPI2 扩展串口) 进入主机，
相机 7 路满载时该路径约 40% 帧被读坏（字节插 0x00/陈旧重复/跳段，闭源 wk2xxx_spi.ko
不可修），INS 塌至 60Hz。根治 = 把 INS 二进制口从 WK2124 迁到 Jetson 原生 UART，
物理上脱离与相机共存的电气/DMA 路径。

**Blocked by:** 三个物理/厂家确认项（见下）。

**Status:** closed-unnecessary（2026-12-07 定因后作废：INS 掉帧根因是 SPI 控制器 runtime suspend，
已由 `eqm5-spi-awake.service` 修复，无需迁移 UART。本票前提"WK2124 读取路径被相机负载拖坏、
闭源驱动无解"不成立，见 docs/INS掉帧60Hz根因-SPI控制器运行时休眠.md）

## 已查明（2026-12-07 软件侧盘点）

- **目标口锁定 `/dev/ttyTHS0`** = `serial@3100000`（aliases `serial0`），DT status=okay，
  全系统唯一空闲原生 UART；`console=ttyTCU0/ttyAMA0` 不占它；`nvgetty.service`
  inactive（enabled，启用前 `systemctl disable nvgetty` 即可）。
- 不可用口：ttyTHS1=CPLD 配置口（相机 SDK 持有）、ttyTHS4=CPLD GPRMC 输出（gpsd 持有）。
- 板卡手册（GEACX1 V13）：48PIN 线束含 **J3/K3=RS232_1**（出厂 RS232，板上收发器）、
  **C4/D4=RS485_1/RS232_2**（默认 485 可重工改 232）、**A4/B4=DEBUG RS232**；
  RS232 电平转换板上自带。
- INS 侧既有实证：GPRMC 口 = RS232@115200（D1 接入 CPLD 工作正常）；
  二进制口电平待万用表确认（推断同族 RS232）。
- **驱动侧改动已定**：`ins570d.launch.py serial_port:=/dev/ttyTHS0`
  （+eqm5_all/sensors_all 透传），115200/BDDB0B 协议不变，半小时含验证。

## 待确认（成败点，三选一路径）

1. **【成败点】RS232_1（J3/K3）/DEBUG（A4/B4）背后是原生 UART 还是 WK2124 空闲口**
   （wk2xxx 探针注册了 ttysWK0/2/3 三个空闲口，板上 3 个 RS232 类连接器与其数量
   吻合——若 RS232_1/DEBUG 接的是 WK 口，本方案绕不开问题本身，退化为重工方案）。
   确认法（任一）：
   - a) TZTEK 问询串口资源分配表（48PIN 线束手册对应表格为图片，需人工读 PDF 图页）；
   - b) 断电+万用表：连通性测试候选连接器 ↔ WK2124 芯片引脚 / ORIN UART 引脚；
   - c) 接线后回环实测：短接候选口 TX↔RX，宿主对 /dev/ttyTHS0 做 echo 回读。
2. **ttyTHS0 物理引出位置**：若在 DEBUG 连接器（A4/B4，RS232 电平）→ INS RS232 直插
   免电平件；若在 40PIN/其它裸 TTL 位 → 需电平转换（INS 口电平万用表确认后选件）。
3. **INS570D 线束**：二进制 TX 现接 WK2124 输入侧的端子位置/可重接性（查线束或问导远）。

## 备选（若确认项 1 判死）

48PIN/32PIN 线束内无其它原生 UART 引出（G3/H3/E3/F3 均为 GPIO）→ 需 TZTEK 重工
飞线原生 UART 或换 DB9 板，工作量升级，随工单①②一并发。

## 实施步骤（确认项闭环后）

1. 断电窗口：INS 二进制 TX+GND 改接 ttyTHS0 对应连接器（RS232 收发器则免电平件；
   裸 TTL 则加转换）；`systemctl disable nvgetty`。
2. 驱动侧：launch 参数改 /dev/ttyTHS0（提前改好备用分支）。
3. 验证判据：`sensors_all` + 相机 7 路同开，**INS link 99~100fps / 63B=0 / xor 缓滴
   ≤4/min 持续 ≥30min**（= 票 01 全部实验的目标形态），chrony 双源存活，
   GPS `#*` 不受影响（授时腿 J2/D1 不动）。

## 工作量

驱动 0.5h（已可预制）+ 接线人工（断电窗口+安全员）+ 验证 0.5 天。

## Comments

**2026-12-07 立票**：垫片方案（票 01）解决授时链闩死；INS 100Hz 判据未达成
（7 路满载 5 分钟塌 60Hz，负载驱动、闭源驱动无解）→ 本票为终局修复。
软件侧今天全部盘点完毕，硬件确认项待人工。
