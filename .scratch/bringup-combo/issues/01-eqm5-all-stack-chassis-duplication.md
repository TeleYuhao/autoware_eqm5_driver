# 01: eqm5_all 与 Autoware 栈组合场景的底盘双开缺口

**Status:** ready-for-agent（2026-11-10 实车实证）
**Priority:** high（实车安全相关——双源 10ms 控制帧）

## 现象

eqm5_all（传感器一键）与 autoware_eqm5.launch.xml（栈，launch_vehicle_interface:=true）
同时运行时，`can_board_driver_node` 双开：eqm5_all 编排起一个、栈 vehicle 链起一个，
rx_only 均默认 false = 双源向 VCU 发 0x301/0x302/0x303 控制帧。

## 根因

eqm5_all.launch.py 无 can 开关（底盘固定编入），设计假设 = 无栈场景；组合场景
（传感器一键 + 外部驱动栈）未覆盖。sensors_all.launch.xml 有"与栈互斥"注释但
eqm5_all 没有。

## 处置

- 临时（已做）：手动 kill eqm5_all 侧底盘，保留栈 vehicle 链（M3 权威口径）
- 正解：eqm5_all.launch.py 加 can:=true 开关（默认 true 保持现行为），组合场景
  传 can:=false；sensors_all 的互斥注释同步迁一份到 eqm5_all 头注释
- 验证：组合场景双开为零 + 单独场景行为不变
