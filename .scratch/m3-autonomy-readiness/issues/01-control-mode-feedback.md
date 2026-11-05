# 01: /vehicle/status/control_mode 发布 + control_mode_request 服务（engage 链闭环）

**Status:** ready-for-agent

**问题（2026-11-05 调查实证）：** Autoware 进入 Autonomous 的链路是
`operation_mode_transition_manager → vehicle_cmd_gate(/control/control_mode_request 服务调用)
→ 车辆接口`，而桥接层**完全没有实现这一环**：

- 不订阅 `autoware_auto_vehicle_msgs/srv/ControlModeCommand`（vehicle_cmd_gate
  的模式切换请求无人应答 → "Autonomous mode change was rejected" 回退）
- 不发布 `/vehicle/status/control_mode`（ControlModeReport）——vehicle_cmd_gate
  与 adapi 无法确认车辆已进入受控状态
- 佐证：`grep control_mode` 桥接层代码零命中；ADR-0003 与
  `eqm5_vehicle_interface/README.md` 待补清单均列为硬性前置（票 09 缺口）

**Scope：**
- [x] vehicle_interface_node 增加服务端 `/control/control_mode_request`
      （autoware_vehicle_msgs/srv/ControlModeCommand）：AUTONOMOUS/MANUAL
      接受并切换内部模式，NO_COMMAND 无操作探活应答，单轴模式拒绝
      （success=false）；rx_only 语义不受影响
- [x] ControlModeReport 10Hz 心跳（随 watchdog 定时器发布，不依赖 actuator
      流；QoS 与 `1a63982` 统一的 reliable 一致）
- [x] 新参数 `gate_control_by_mode`（默认 false）：engage 全链上车验证前置
      true 才按模式门禁指令——默认保持既有行为，避免未验证先锁死
- [x] 容器内整仓构建通过（20 包 0 失败，2026-11-05）
- [x] 无硬件闭环冒烟（2026-11-05，容器内独立起节点模拟 transition manager
      调用方）：初始 NOT_READY(6) → AUTONOMOUS 请求 success=True 且
      ControlModeReport 变 1 → MANUAL 请求 success=True 且变 4，
      节点日志 engage/disengage accepted 齐全。测试环境坑（与代码无关）：
      CYCLONEDDS_URI 绑定未接线 eno1 会断 DDS 发现，测试需 -e CYCLONEDDS_URI=
- [ ] 上车验收：engage 全链（诊断图绿 → change_to_autonomous → 桥接层
      收到请求 → control_mode=AUTONOMOUS 回报 → 状态机 Driving）；
      验证通过后置 `gate_control_by_mode:=true` 并把默认值翻转

**Blocked by:** 无（代码侧）；上车验收项依赖 M3 标定闭环（02）

## Comments

**2026-11-05 创建：** 证据链来自四问调查（engage 4 层门 + 桥接层 6 道门
盘点）。本票是 ADR-0003 列的 engage 硬前置，优先级最高。
