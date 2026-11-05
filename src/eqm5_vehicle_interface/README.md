# eqm5_vehicle_interface

EQM5（吉ADZ7223）Autoware 车辆接口**桥接层**：把 Autoware 车辆指令/状态契约
与万集 CAN 板驱动（`can_board_driver`，`common_msgs_humble` 协议）互译。
`can_board_driver` 保持厂商协议语义不动，全部 Autoware 侧映射（档位枚举、
方向盘↔轮胎角换算、踏板↔加速度映射、灯光位）在本包参数化完成（ADR-0003）。

## 数据流

```
Autoware                                    万集 CAN 板
------                                      ------------
/control/command/control_cmd      ─┐
/control/command/gear_cmd           │
/control/command/turn_indicators_cmd├─ 桥接 ─> controllon（踏板%/档位）
/control/command/hazard_lights_cmd  │          controllat（方向盘角度 deg + 灯光位）
/control/command/emergency_cmd（优先）┘

/vehicle/status/velocity_status  <┐
/vehicle/status/steering_status  <─┼─ 桥接 <── actuator（speed km/h、epsangle deg、gear，10 Hz）
/vehicle/status/gear_status      <┘
```

## 安全

- 桥接层 0.5 s 指令看门狗：Autoware 静默 → `isvalid=0` 零值指令（与驱动侧
  500 ms 看门狗构成双层 fail-safe，见仓库根 README 安全提示）
- `emergency_cmd` 优先：100% 制动保持
- 本包 launch 默认 `rx_only:=true`（只收反馈不发控制帧）；**实车权威入口是
  `eqm5_vehicle_launch` 的 `vehicle_interface.launch.xml`**，本包 launch 仅台架单测用

## 编译（依赖 Autoware 消息层）

本包是仓库内唯一依赖 `autoware_control_msgs`/`autoware_vehicle_msgs`
（Autoware 主栈）的包，另依赖本仓库 `common_msgs_humble`：

```bash
# X1：Autoware 1.8 安装层直接提供消息
source /opt/ros/humble/setup.bash && source /opt/autoware/setup.bash

# 开发机：挂预编译消息层（无 setup.bash，手工挂前缀）
source /opt/ros/humble/setup.bash
for p in ~/Code/Autoware_tools/autoware_msgs_prebuilt/*/; do
  export AMENT_PREFIX_PATH="$p:$AMENT_PREFIX_PATH"
  export CMAKE_PREFIX_PATH="$p:$CMAKE_PREFIX_PATH"
done

colcon build --symlink-install --packages-select eqm5_vehicle_interface
```

纯传感器环境（无 Autoware 层）整仓构建时 `--packages-skip eqm5_vehicle_interface` 跳过本包。

## 上车验收清单（M3 放开控制前逐项确认）

1. **转向符号**：小角度正向轮胎角指令 → 观察车轮方向，反了则翻 `steering_sign`
2. **方向盘/轮胎角比**：`max_steer_wheel_deg`/`max_steer_tire_deg`（当前按物理
   极限 470/40 粗估），阿克曼打死回正实测后精化 `publish_lateral`
3. **档位枚举**：CAN 板档位编码 vs `gear_to_can`/`map_gear` 映射实测
4. **踏板映射**：低速场地测试，调 `max_pedal_accel_mps2` 与 `brake_bias`
5. **灯光位**：与 CAN 板确认 0 Off / 1 Left / 2 Right / 3 Hazard 约定

## 待补（M3 前置）

- ~~`/vehicle/status/control_mode` 发布与 engage 接线~~（**已实现 2026-11-05**：
  服务端 `/control/control_mode_request`（autoware_vehicle_msgs/srv/ControlModeCommand，
  应答 AUTONOMOUS/MANUAL）+ ControlModeReport 10Hz 心跳；`operation_mode_transition_manager`
  消费两者，engage 链代码侧打通。新参数 `gate_control_by_mode`（默认 false 保持
  既有行为）——上车验证 engage 全链后置 true 才按模式门禁指令。上车验收见
  `.scratch/m3-autonomy-readiness/issues/01`）
- ~~TurnIndicatorsStatus / HazardLightsStatus 状态回读~~（**已实现**，`1a63982`：
  `actuator` 的 `lights`/`turnlight` 位 → 两个状态话题）
