# 03: 双闪下发支持——等厂商确认 0x303 bit12

**Status:** needs-info

**问题（2026-11-05 代码盘点）：** 桥接层 `light_cmd()` 会发 `3=Hazard`
（`vehicle_interface_node.cpp:308-315`），但驱动侧 0x303 编码
（`can_board_driver.cpp:474-483`）只识别 1=TurnLeft / 2=TurnRight，
3 落 Off——**双闪下发实际不可用**。

**根因：** 协议无双闪独立位；厂商曾在 bit12（转向灯区保留位）承诺双闪，
但写保留位曾导致底盘丢整帧（`can_board_driver` selftest 0x303 保留位
守卫即源于此），已主动移除、待厂商确认。

**Scope：**
- [ ] 向厂商书面确认 bit12 双闪语义与安全性（禁止在确认前写任何保留位）
- [ ] 确认后：0x303 编码加 Hazard 位 + selftest 用例（含"灯位 3"的编码断言）
- [ ] 实车验证双闪点亮/熄灭

**Blocked by:** 厂商确认（外部依赖）

## Comments

**2026-11-05 创建：** M3 验收清单五项中唯一"未过"项。应急场景
（Autoware HazardLightsCommand）依赖此位。
