# 相机容器化：设备透传清单与运行参数

> 用途：把 `eqm5_camera` 纳入 Autoware 容器时的 docker/compose 粘贴源。
> 前提：宿主机已跑 `src/eqm5_camera/scripts/setup_env.sh`（udev+systemd 一次性）；
> 容器 privileged（Autoware 栈容器已是），/dev 与 /sys 直通后**无需**容器内再授权。

## 1. 设备/系统透传清单

| 类别 | 路径 | 用途 | 备注 |
|---|---|---|---|
| V4L2 | `/dev/video*` | GMSL 采集 | 起节点后出现 |
| GMSL | `/dev/gmslcam*` | 解串器设备 | 可能不存在，存在则透传 |
| 串口 | `/dev/ttyTHS*` `/dev/ttysWK*` | 相机板通信（SDK init 用） | 与 INS 的 ttysWK1 并存 |
| I2C | `/dev/i2c-*` | `reset_power` 的 i2ctransfer 上/下电 | 建议 `--privileged` 免逐个挑 |
| GPIO(sysfs) | `/sys/class/tz_gpio/`（目录直通） | 解串器上/下电 echo | tmpfs 类节点，容器内写需 privileged |
| 内核模块 | `/lib/modules:ro` | 容器内 modprobe i2c-mux-pca954x（若不在宿主做） | 也可宿主机 setup_env 代做 |
| agnocast | agnocast 内核态随 `/dev`+eBPF，用户态随容器镜像 | 零拷贝传输 | 票 08 基础设施已闭环 |

docker run 最小增量（在 Autoware 容器现有参数之上）：

```bash
--privileged                      # tz_gpio sysfs 写 + i2c 直通（栈容器已具备则免）
-v /lib/modules:/lib/modules:ro   # 仅当需要在容器内 modprobe
# /dev 已由 --privileged 直通；非 privileged 方案见"最小透传"节
```

## 2. 最小透传（非 privileged 备选，逐项列举）

```bash
--device /dev/video0 --device /dev/video1 --device /dev/video2 --device /dev/video3 \
--device /dev/video4 --device /dev/video6 --device /dev/video7 \
--device /dev/ttyTHS0 --device /dev/ttyTHS1 --device /dev/ttysWK1 --device /dev/ttysWK2 \
--device /dev/i2c-7 --device /dev/i2c-8 --device /dev/i2c-9 \
-v /sys/class/tz_gpio:/sys/class/tz_gpio \
-v /lib/modules:/lib/modules:ro
```
（设备号以车机 `ls /dev/video*` 实际输出为准；i2c 总线号见 `reset_power` 各板卡分支）

## 3. 环境变量（与 Autoware 栈对齐——SHM 域一致性的关键）

| 变量 | 要求 | 说明 |
|---|---|---|
| `CYCLONEDDS_URI` | **必须与 Autoware 栈同源** | 容器 env hook 会重写 URI（AGENTS 已知坑：清空须在所有 source 之后）；相机节点与栈同容器后天然一致 |
| `ENABLE_AGNOCAST` | `=1` 走 agnocast，缺省 DDS | 需二进制带 `EQM5_AGNOCAST=ON` 编译，见车测指南 §5 |
| `CAMERA_STAMP_OFFSET_NS` | 可选 | 票③标定补偿；参数 `stamp_offset_ns` 优先 |

## 4. 生命周期与安全

- 相机节点随容器起停；`reset_power` 每次节点启动执行（解串器上下电 3s）——**编排里相机必须在授时门放行后起**（eqm5_sensors_bringup 的 `eqm5_all.launch.py` 已内置）
- **CAN 安全**：`can_board_driver` rx_only 默认 false（发真控制帧），进容器后仍受 vehicle_interface/M3 授权流程门控，勿在采集场景裸起
- 故障隔离：相机 SDK 崩溃不应带崩 Autoware 容器——建议按组件重启策略（systemd/容器 restart policy）而非整容器重启
