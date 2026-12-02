# EQM5 授时与时基统一方案（现行生产架构）

> **现行架构（2026-12-02 更新）**：**GPS → 域控（gpsd/PPS → chrony 锁主机钟）→ 域控 PTP GM（eno1）→ 激光雷达**。
> 原 v1「INS 软件步进校主机钟（`clock_settime`）」已从全车生产编排取消（默认 `false`/`0`），节点内步进代码仅作极端应急 fallback 保留。

---

## 1. 现行生产授时链路

```
GNSS/CPLD（域控 GEACX1 内置授时枢纽）
   ├─ GPRMC (/dev/ttyTHS4 @9600) + PPS (/dev/pps1, nvpps)
   │     └─> gpsd ─> chrony（单源锁定主机钟 CLOCK_REALTIME，不再步进）
   │
   └─ 主机钟 CLOCK_REALTIME（全车统一 UTC 时基）
         ├─> eno1 PHC (ptp4l GM, UDPv4/E2E, utc_offset=0)
         │     └─> 4× Vanjee 激光雷达（PTP 从时钟锁定，包内输出 UTC）
         │           ├─ left / right / rear：use_sensor_time=true（不配 offset）
         │           └─ front：暂保持 false（待恢复上电与锁定实证后单独翻转）
         ├─> 7× GMSL 相机：V4L2 硬件捕获时间（RTCPU/TSC）→ rtcpuToRealtime() → CLOCK_REALTIME
         │     └─ 可选常数平移 stamp_offset_ns（默认 0）
         ├─> 2× ARS408 / 底盘 CAN / mcap 录包：发布或收包时刻（主机钟）
         └─> INS570D：use_gps_time=true（协议 GPS→UTC 纳秒），sync_host_clock=false（不步进）
```

### 核心设计原则

1. **单一系统钟调节者**：主机系统钟 `CLOCK_REALTIME` 由 `chrony`（`GPSD` + `PPS` 参考源）平滑锁定维持，不再由 `ins570d_node` 通过 `clock_settime` 跳变步进，避免多节点运行时系统时间突变导致滤波器发散、帧龄异常或授时拉锯。
2. **雷达走 PTP 设备采集时戳**：4× Vanjee 雷达由域控 `eno1` 的 `ptp4l` Grandmaster 同步。GM Announce 的 `utc_offset` 已设为 `0`（与 PHC 走 UTC 一致），雷达原生输出 UTC；驱动侧在 [`vanjee_decoder_base.hpp`](../src/nebula_vanjee/vanjee_decoders/include/vanjee_decoders/vanjee_decoder_base.hpp) 提供 `decoder.timestamp_offset_sec`（默认 `0.0`，仅 `use_sensor_time=true` 时生效），并在 wrapper 层做两项只报不改的守卫：
   - **失锁告警**：包内 `clock_source != 3`（PTP）按 5s 节流打 `ERROR`（`use_sensor_time=true`）或 `WARN`（`false`）。
   - **时间尺度合理性门（`VANJEE_STAMP_SCALE_GATE_NS`）**：换算后帧时间戳与主机 `CLOCK_REALTIME` 相差超 5s 即 5s 节流打 `ERROR`（`Vanjee time scale gate`），只报不纠正、不回退、不丢帧。
3. **相机走主机实时钟锚定的捕获戳**：`eqm5_camera` 从 V4L2 buffer 取 RTCPU/TSC 捕获时间戳经 `rtcpuToRealtime()` 映射到主机 `CLOCK_REALTIME`，主机钟已锁即天然与全车同一时基对齐；暂未启用 CPLD 上升沿锁存读回通路（票 12 已降级为可选精化项）。

---

## 2. 现行参数与开关速查（真实默认值）

| 参数 / 配置 | 当前默认值 | 作用与说明 | 回滚 / 应急切换 |
|---|---|---|---|
| `ins_sync_host_clock`（`eqm5_all` / `eqm5_all_rgb8`） | `false` | 生产编排默认不下发 INS 步进 | 仅极端应急：`ins_sync_host_clock:=true`（须保授时门且先停其余传感器） |
| `sync_host_clock`（`ins570d` / `sensors_all`） | `false` | `ins570d_node` 是否调用 `clock_settime` | 同上；正常生产禁开 |
| `INS_SYNC_HOST_CLOCK`（`tools/ops/start_all_sensors_terminals.sh`） | `0` | 遗留分终端脚本全启时是否下发步进 | `=1` 仅作 v1 应急回退 |
| `use_gps_time`（`ins570d`） | `true` | INS 话题使用协议 GPS→UTC 时间戳 | `use_gps_time:=false` 退回主机钟 |
| `use_sensor_time`（`Vanjee750_{left,right}`、`Vanjee760_rear`） | `true` | 点云采用雷达包内设备采集时戳 | 改为 `false` 退回主机收包戳（symlink-install 重启即生效） |
| `use_sensor_time`（`Vanjee760_front`） | `false` | 前雷达暂缺自身 PTP 锁定证据，保持收包戳 | 恢复上电并核对设备侧 `utc_offset=0` 后单独切 `true` |
| `decoder.timestamp_offset_sec`（`nebula_vanjee`） | `0.0` | PTP/TAI→UTC 时间尺度换算（GM `utc_offset=0` 时无需配置） | 仅当 GM `utc_offset` 回到 `37` 时配 `-37.0` |
| `stamp_offset_ns`（`eqm5_camera`） | `0` | 相机时间戳常数平移（`0` 时回退环境变量 `CAMERA_STAMP_OFFSET_NS`） | 设 `0` 并 `unset CAMERA_STAMP_OFFSET_NS` |
| `TIMESYNC_GATE` / `TIMESYNC_GATE_TIMEOUT_S` / `TIMESYNC_GATE_THRESHOLD_MS` | `wait` / `60` / `200` | 启动授时门控制 | `gate_timeout_s:=0` 或 `TIMESYNC_GATE=skip` 立即放行 |
| `TIMESYNC_GATE_SOURCE`（环境变量） | `ins` | 门判据：`ins` 监看 `/tmp/eqm5_ins.log`；`chrony` 校验 `GPSD`/`PPS` 锁定 | `unset TIMESYNC_GATE_SOURCE` 恢复默认 |

---

## 3. 部署、验证与日常排查工具

- **主机端部署与体检手册**：[`授时v2-部署与验证说明.md`](授时v2-部署与验证说明.md)（`gpsd`、`chrony` 单源配置、`check_timesync.sh`、`switch_cpld_source.sh`）。

| 工具 | 路径 | 用途 |
|---|---|---|
| 域控授时一键体检 | `.scratch/timesync/tools/check_timesync.sh` | 检查 `gpsd` / `TPV` / `GPRMC`（防室内 `2020` 假日期）/ `/dev/pps1` / `chrony` 锁定状态 |
| 全传感器 δ 对齐报告 | `src/eqm5_ins570d/tools/timesync_report.py <bag>` | 录包后一键输出雷达 / 相机 / 毫米波 vs IMU 偏差与漂移率 |
| 雷达−IMU 快检 | `src/eqm5_ins570d/tools/timesync_check.py <bag>` | 检查雷达点云与前向 IMU 时间戳差（对齐参考：mean ≈ 5ms、无漂移） |
| 雷达时钟源判定（D1） | `src/nebula_vanjee/nebula_vanjee/tools/lidar_clock_verdict.py` | 校验包内 `clock_source` 分布与包钟斜率（`test_lidar_clock_verdict.py` 覆盖合成单测） |
| 相机延迟标定 | `tools/calib/calib_camera_latency.py` | 基于图像运动能量与 IMU 角速度互相关标定 `stamp_offset_ns` |
| INS 自检与启动门测试 | `src/eqm5_ins570d/selftest.sh`、`src/eqm5_ins570d/tools/test_*.sh` | INS 协议自检（183 项）与授时门/启动顺序回归 |

---

## 4. 应急步进 Fallback（已退出生产，仅排障应急）

生产环境已完全取消 INS 软件步进。仅当 `chrony` 链路异常且需要临时拉齐主机钟时，方可按以下约束启用应急步进：

1. **必须先停掉其余传感器与 Autoware 栈**，再带门启动：`ros2 launch eqm5_sensors_bringup eqm5_all.launch.py ins_sync_host_clock:=true`（若用非 root 用户且未置容器特权，需为 `ins570d_node` 配置 `CAP_SYS_TIME`）。
2. 禁止在 `chrony` 正常锁定期间同时开启 `sync_host_clock=true`，避免两个调钟方互相拉扯。
3. 回滚默认行为只需移除 `ins_sync_host_clock:=true`（恢复默认 `false`）。

---

## 5. 待收尾事项

1. **前雷达（760 front）翻转**：设备恢复供电并确认 PTP 锁定、设备侧 `utc_offset=0` 后，将 `Vanjee760_front.param.yaml` 的 `use_sensor_time` 切为 `true`。
2. **750E 状态包与失锁注入补测**：补齐 750E 状态包 byte72 在 PTP 下的枚举实测，以及断开 GM 后的失锁漂移观测（票 11）。
3. **相机固定延迟标定**：在全链路授时稳定后用 `tools/calib/calib_camera_latency.py` 复测确定是否需要启用非零 `stamp_offset_ns`（票 03）。
4. **授时门默认判据切换**：确认 `TIMESYNC_GATE_SOURCE=chrony` 在外场长期稳定后评估是否设为默认（票 08）。

---

## 6. 全车时基总览（与各传感器口径对照）

| 传感器 / 模块 | 时间戳来源 | 时间尺度 | 误差守卫 / 备注 |
|---|---|---|---|
| **INS570D**（IMU / GNSS / Twist） | 设备协议 GPS 时间（`use_gps_time=true`） | UTC（GPS − 18s 闰秒） | L1/L2 毒帧门 + L3 戳跳变守卫（>2s 拒收） |
| **Vanjee 750 左 / 右、760 后** | 雷达包内采集时间（`use_sensor_time=true`） | UTC（GM `utc_offset=0`） | `clock_source != 3` 告警 + 5s `VANJEE_STAMP_SCALE_GATE_NS` 合理性门 |
| **Vanjee 760 前** | 主机 UDP 收包时间（`use_sensor_time=false`） | 主机 `CLOCK_REALTIME` | 暂缺 PTP 锁定实证，待恢复后单独切换 |
| **7× GMSL 相机** | V4L2 RTCPU/TSC → `CLOCK_REALTIME` | 主机 `CLOCK_REALTIME` | `stamp_offset_ns` 默认 `0` |
| **2× ARS408 / 底盘 CAN / mcap** | 节点发布或收包 `now()` | 主机 `CLOCK_REALTIME` | 跟随 `chrony` 锁定后的主机钟 |

---

## 7. 域控硬授时与 PTP 架构详情（GEACX1 + linuxptp）

### 7.1 硬件与内核链路实测口径

- **GPRMC 串口**：`/dev/ttyTHS4`@9600（GEACX1 手册 p51 正确，p60/p64 的 `ttyTHS1` 为 `cpld-test` 配置口@115200）。室内无 GNSS 信号时 CPLD 输出状态 `V` + 日期 `010120`（2020-01-01），`gpsd`/门控/体检脚本均须校验状态位 `A` 与日期合理域。
- **PPS 内核链路**：CPLD PPS → GPIO（`c2f0000.gpio#4`）→ `nvpps` → `/dev/pps1`（1Hz、抖动约 16μs），`chrony` 通过 `SHM 0 (GPSD)` + `/dev/pps1 (PPS)` 单源锁定主机钟（已移除公网 NTP）。
- **CPLD 时源切换**：外部 INS（J2=PPS TTL、D1=GPRMC RS232@115200）接入后通过 `tztek-jetson-tool-cpld-test -d /dev/ttyTHS1 -t 3 -l 232 -b 9600` 切换并重启 `gpsd` / `chrony`（详见 [`授时v2-部署与验证说明.md`](授时v2-部署与验证说明.md) 与 `.scratch/timesync/issues/09-ins-wiring-cpld-switch.md`）。

### 7.2 域控 PTP Grandmaster 与雷达时间尺度约定

- **主机侧 GM**：`eno1`（`192.168.10.88/24`）具备 PHC（`ptp0`）及硬件时间戳/onestep 能力，运行 `ptp4l`（UDPv4/E2E Grandmaster）与 `phc2sys` 常驻服务（由 `autoware_eqm5` 仓维护）。
- **时间尺度一致性规则（2026-12-02 实证定案）**：
  - GM `ptp-eno1.conf` 已置 `utc_offset=0`（PHC 走 UTC，Announce 声明 0 与之对齐），750E 与 `utc_offset=0` 的 760A 均原生输出 UTC，驱动 `decoder.timestamp_offset_sec` 保持 `0.0`；
  - 760A 设备侧 Web 配置（`POST /customer/devparam?op=query`）中的 `utc_offset` 须保持 `0`（若设备侧为 `37` 而 GM 声明 `0`，设备会反向偏移 −37s）；
  - rear 760A 帧周期 99.950ms 相对 750E（100.000ms 同相）存在 ±50ms 扫描相位扫动，属于扫描机制而非时戳偏差。

### 7.3 关联票据索引（`.scratch/timesync/issues/`）

| 票 | 主题 | 状态 |
|---|---|---|
| 01–06 | 启动授时门、D1 判定、相机标定、工具扩展、文档基线、INS 退化 | 见各票记录 |
| 07 | 主机钟授时软件栈（`gpsd` + `chrony` 单源） | 已部署 |
| 08 | 授时门改造（`TIMESYNC_GATE_SOURCE=chrony`） | 已离线开发，待默认切换评估 |
| 09 | INS 接线（J2/D1）与 CPLD 时源切换 | 见票内实操步骤 |
| 10 | INS 软件步进退为 fallback | 生产已默认关闭，代码保留应急 |
| 11 | 雷达外部授时（PTP 主线） | left/right/rear 已切 `true`，front 待自身证据 |
| 12 | 相机 CPLD 触发时间戳 | 降级为可选精化项 |
