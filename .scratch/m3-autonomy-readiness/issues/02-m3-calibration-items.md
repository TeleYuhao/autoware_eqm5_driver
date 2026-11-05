# 02: M3 上车标定闭环——转向比 / 踏板映射

**Status:** ready-for-human

**问题（2026-11-05 代码盘点）：** 桥接层两处映射仍是未实测的占位值：
- 方向盘/轮胎角比 `470/40`：`vehicle_interface_node.cpp:321` 注释
  "TODO refine on vehicle (lock-to-lock test)"——方向盘 ±470° 对应轮胎
  ±40° 是初猜，实车 lock-to-lock 实测前横向控制增益未知
- 踏板映射 `max_pedal_accel=2.5` / `brake_bias=1.0`：`config/vehicle_interface.param.yaml`
  纯默认值，无实测记录；纵向加速度→踏板开度线性映射未经标定
- 转向符号 `steering_sign` 反馈侧已实车验证（`:22`），下发侧未正式勾

**Scope（上车操作）：**
- [ ] lock-to-lock 实测方向盘角 vs 轮胎角（前轮转角仪或横摆率反推），修正比值
- [ ] 分段油门/制动踏板阶跃实测 accel→pedal 曲线，修 `max_pedal_accel`/`brake_bias`
- [ ] 实测后更新 `config/vehicle_interface.param.yaml` 与 README 验收清单勾选

**Blocked by:** 01（engage 链通了才好做闭环标定）；实车 + 安全员在场

## Comments

**2026-11-05 创建：** M3 验收清单（README.md:53-66）五项中此项为
"待确认"两枚。影响：横向增益错→画龙；纵向映射错→加速度跟随失真。
