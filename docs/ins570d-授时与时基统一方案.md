# INS570D 授时与时基统一方案（上车执行手册）

> 2026-10-26 制定。配套代码：本仓库 main 分支（含 GPS 打戳 + δ 测量 + 步进授时）。
> 执行人上车按顺序做即可，全程预计 30~60 分钟（不含部署）。

> **2026-12-02 状态注（票 07）**：本文为设计史文档，下文默认值按当时设计写成。
> 现状：INS 生产编排默认不下发步进（`INS_SYNC_HOST_CLOCK` 默认 0 / `ins_sync_host_clock`
> 默认 false，票 07 步 1 已落地，步进退为应急 fallback）；雷达 `use_sensor_time`
> 切换能力已落地（`decoder.timestamp_offset_sec` 可用，票 07 步 2），且 left/right/rear
> 三台已于 2026-12-02 经用户授权翻转为 `true`（不配置 offset：GM utc_offset 0 下雷达原生输出 UTC，2026-12-02 14:10 实证），
> front 仍 false 待其自身证据（票 07 步 4）。以下各参数表已逐行加注，正文不改写。

## 1. 背景：为什么现在必须管授时

车上的时间来源现状：

| 传感器 | 时间戳来源 | 说明 |
|---|---|---|
| INS570D（IMU/fix/twist/heading） | **GPS 时间**（设备钟，0.25ms 分辨率） | 本仓库 2026-10-26 起默认 |
| 4×VanJee 雷达、7×GMSL 相机、毫米波、CAN、rosbag2 录包 | **主机时间**（Jetson 系统钟） | 未改 |

主机钟没有任何授时维持（全仓库无 chrony/NTP/PPS 配置，INS570D 的 PPS/NTP
硬件输出也没有接进车机）。它只在某次联网或手工设置时对过一次，之后按晶振
漂移走（普通晶振 20~50ppm ≈ **每天漂 2~5 秒**）。

两个时基差 δ 的后果：

- **δ 秒级**：Autoware 畸变校正拿 IMU 戳对齐雷达点云时间窗，IMU 整体漂出
  窗外 → 去畸变失效，地图回到涂抹状态；
- **δ 数十 ms**：deskew 参考系统性错 δ（4 m/s 车速下 10ms ≈ 4cm 沿向）；
- **未来录包**：IMU/fix 已是 GPS 时基，与雷达/录包时间线混用，离线管线
  （concat、SLAM 时间匹配）同样受 δ 影响。

**结论：授时必须做。本方案用 GPS（INS570D 自身）做时间源——它是车上唯一
的精确时间源，不需要外加任何硬件。**

## 2. 上车流程

### 第 0 步：部署新驱动

```bash
cd ~/autoware_eqm5_driver        # 车端工作区路径按实际
git pull
colcon build --packages-select eqm5_ins570d
```

### 第 0 步附：一次性部署（授时权限与 chrony）

**CAP_SYS_TIME setcap 标准部署（决策项 D3，待上车确认）**：步进授时需要
CAP_SYS_TIME。标准做法是只给 INS 节点二进制授权，**不用 root 跑整个节点**：

```bash
NODE_BIN=$(readlink -f install/eqm5_ins570d/lib/eqm5_ins570d/ins570d_node)
sudo setcap cap_sys_time+ep "$NODE_BIN"
getcap "$NODE_BIN"        # 应显示 cap_sys_time=ep
```

注意：`colcon build` 重新链接后 capability 会丢失，**重编后需重新执行**并用
`getcap` 复查。没配好时节点会打印
`clock_settime failed (Operation not permitted) — disabling sync_host_clock`
并自动关闭授时（链路统计 `sync_steps` 不再增长）。

**chrony 处置（决策项 D2，待上车确认）**：本车机 chronyd 对公网 NTP
（2026-10-26 实测 active）。推荐纯 GPS 授时配置：

```bash
sudo systemctl disable --now chrony    # 推荐：避免 GPS 步进后的残差被公网 NTP 缓慢拉回
```

若需保留 chrony（车间在线场景），接受数十 ms 级拉锯即可——两者时间源同为
UTC，不会发散；车间离线时 chrony 自动失效，不影响 GPS 步进。
上车确认后把最终处置写回本节。

### 第 1 步：测量当前偏差 δ（不启授时，只看数）

只启动 INS（其他传感器不动）：

```bash
ros2 launch eqm5_ins570d ins570d.launch.py
```

看每 5s 一行的链路统计里的 `gps_host_offset=+X.Xms`（主机钟 − GPS 钟，
**正 = 主机快**）：

```
[INFO] link: 82.5 fps (63B=... 88B=...) xor_fail=0 buffered=0 gps_stamp_fallback=0 gps_host_offset=+12345.6ms sync_steps=0
```

**把读数记录下来**（这是决策依据），同时确认 `gps_stamp_fallback=0`
（恒 0 说明 GPS 打戳链路健康；持续增长说明设备时间无效，先查定位状态）。

### 第 2 步：按 δ 决策

| δ 读数 | 判定 | 动作 |
|---|---|---|
| \|δ\| < 50ms | 主机钟基本准 | 可直接进第 3 步，也可暂不授时（见 §4 备选 B） |
| 50ms ≤ \|δ\| < 1s | 明显漂移 | 进第 3 步（建议） |
| \|δ\| ≥ 1s | 必须处理 | **必须**进第 3 步，否则畸变校正受影响 |

### 第 3 步：启用授时（步进校钟）

```bash
ros2 launch eqm5_ins570d ins570d.launch.py sync_host_clock:=true
```

行为：偏差超过 `sync_step_threshold_ms`（默认 200ms）时，用 GPS 时间一次性
步进主机钟（`clock_settime`），日志出现
`host clock stepped by +X.XXX s to GPS time (sync_steps=N)`。

**两个注意事项**：

1. **需要 CAP_SYS_TIME**。车端节点以非 root 跑的话，标准部署是 setcap
   （见第 0 步附）；缺权限时会看到
   `clock_settime failed (Operation not permitted) — disabling sync_host_clock`；
2. **步进瞬间系统钟跳变**。正在跑的其他节点（雷达/相机驱动、TF）会看到时间
   跳变。现在默认顺序由一键启动脚本自动保证（无参数全启时 INS 最先启动，
   授时门放行后才起其余组件，见 §3 参数表 `TIMESYNC_GATE*`）；
   手工操作时仍按老规矩：**首次步进在其他传感器启动前完成**，或步进后重启
   全部传感器。之后的维护性步进（主机钟慢慢漂过阈值）是小幅跳变，重启一次即可。

### 第 4 步：验证清单

全部通过即收工：

```bash
# 1. 链路统计健康（INS 窗口）：
#    gps_stamp_fallback=0 恒成立
#    gps_host_offset 在 ±阈值内（授时后应接近 0，随漂移缓慢增长，超阈值自动步进）
#    sync_steps >= 1（首次启用了授时的话）
#
# 2. 全传感器启动后，录 1 分钟包并检查 IMU-雷达时间对齐：
#    注意 -d 是分片时长而非自动停止（实测会一直录到手动打断），用 timeout 控时长
timeout -s INT 60 ros2 bag record -o /tmp/timesync_check \
    /sensing/imu/imu_data /sensing/lidar/front/pointcloud_raw_ex
#    分析：python3 src/eqm5_ins570d/tools/timesync_check.py /tmp/timesync_check
#    判定（2026-10-26 实车实测基准）：lidar−前向IMU 戳差 mean≈5ms/max≈10ms（IMU 100Hz
#    半周期）、数分钟无漂移趋势 = 两时基已合并；恒定偏差 >30ms = 时基未合并，查授时/chrony
#    回放/读取检查：imu stamp 与最新 lidar stamp 差值应在几十 ms 内
#    （也可直接 python 读两条消息的 header.stamp 相减）
#
# 3. （可选）白停 10 分钟再看 gps_host_offset：估算本机真实漂移率，
#    判断 sync_step_threshold_ms=200 是否合适（漂移太快可调小）。
```

### 常见问题

- **本车机 chrony 在跑**（2026-10-26 实测：chronyd active，对公网 NTP，误差
  ~20ms 内）：GPS 步进与 chrony 会同时管主机钟。两者时间源一致（GPS 换算即
  UTC，NTP 也是 UTC），偏差仅数十 ms，不会打架；但 chrony 会把 GPS 步进后的
  残差缓慢拉回 NTP。要"纯 GPS 授时"就 `sudo systemctl disable --now chrony`；
  车间离线时 chrony 自动失效，GPS 步进不受影响。

- **`gps_stamp_fallback` 持续增长**：设备 GPS 时间无效（周内秒=0/周过小），
  先确认 INS 已定位（`/sensing/gnss/fix` status 非 NO_FIX）；地下车库/首冷启动
  属正常，出库定位后恢复。
- **授时后时间"倒退"了**：主机钟本来快于 GPS，步进回拨是预期行为；若回拨
  幅度大，重跑一次第 1 步确认 δ 读数是否吻合。
- **不想动系统钟**：保持 `sync_host_clock:=false`，只把 δ 记下来——但两个
  时基的 δ 就始终存在，见 §4 备选 B 的限制。

## 3. 参数速查

| 参数 | 默认 | 含义 |
|---|---|---|
| `use_gps_time` | `true` | IMU/fix 等消息用 GPS 时间打戳 |
| `sync_host_clock` | `false` | 用 GPS 时间步进校主机钟（需 CAP_SYS_TIME） |
| `sync_step_threshold_ms` | `200` | 步进阈值 |
| `INS_SYNC_HOST_CLOCK` | `1` | 一键启动全启时下发 `sync_host_clock`（0=不下发，回滚）**（2026-12-02 票 07 步 1：已落地默认 0/不下发，步进仅应急）** |
| `TIMESYNC_GATE` | `wait` | 授时门：`wait`=等待授时完成，`skip`=跳过等待 |
| `TIMESYNC_GATE_TIMEOUT_S` | `60` | 授时门超时（秒），超时告警放行不阻塞出车 |
| `TIMESYNC_GATE_THRESHOLD_MS` | `200` | 授时门收敛阈值（ms），与 `sync_step_threshold_ms` 对齐 |

后四个是一键启动脚本（`start_all_sensors_terminals.sh` / `start_all_sensors.sh`）
的环境变量，仅在**无参数全启**时生效：INS 最先启动 → 授时门放行 → 其余组件；
单独启动某组件（如 `ins`）行为与历史版本一致。门逻辑与离线测试见
`src/eqm5_ins570d/tools/timesync_gate.sh` 与同目录 `test_*.sh`。
完全回滚旧启动行为：`INS_SYNC_HOST_CLOCK=0 TIMESYNC_GATE=skip`。

链路统计行字段：`gps_stamp_fallback`（GPS 打戳回退数，应恒 0）、
`gps_host_offset`（主机钟−GPS 钟 ms）、`sync_steps`（授时步进次数）。

## 4. 备选路线（为什么主选 GPS 步进）

- **B. 全部退回主机时间**（`use_gps_time:=false`）：单时基、一致性恢复，
  但回到主机钟抖动（实测 dt std 7.4ms/max 165ms）且 δ 依旧存在只是被隐藏；
  仅作为部署出问题时的临时退路。
- **C. chrony 对公网 NTP**：车间在线时可用，精度 ~10ms 级且依赖网络；
  无 GPS 步进精准（μs 级）也不依赖网络。可作为 root 不可得时的降级。
- **不用 PPS 的原因**：INS570D 的 PPS/NTP 输出没有接线进车机（全仓库无
  任何痕迹），走硬件需要加线与设备配置，收益相对 GPS 步进（μs 级对时，
  已满足全部下游需求）不成比例。

## 5. 本次改动清单（本仓库）

- `src/ins570d_node.cpp`：GPS 打戳 + 回退守卫 + δ 测量 + `sync_host_clock` 步进授时
- `include/eqm5_ins570d/ins570d_protocol.h`：`gps_week_tow_to_unix_nanos`（GPS→UTC 纳秒）
- `test/selftest.cpp`：T9 GPS 时间换算（140 项全过）
- `launch/ins570d.launch.py`：`use_gps_time` / `sync_host_clock` 启动参数
- 验证：humble 容器 colcon 构建通过；PTY 全链路 437 帧四话题通过

## 6. 全车时基总览（传感器级对齐，授时 spec 收尾章）

> 一处说清：时间从哪来、谁跟谁对齐、出问题怎么回滚。
> 实测数字的溯源票在 `.scratch/timesync/issues/`。

### 6.1 时源与继承链

**唯一绝对时源：INS570D 的协议 GPS 时间**（μs 级，换算 UTC 减 18s 跳秒）。

```
INS570D GPS ──(INS 消息打戳, use_gps_time)──> IMU/fix/twist/heading 话题
     │
     └─(sync_host_clock 步进, 阈值 200ms)──> Jetson 主机钟
              │   [2026-12-02 注: 票 07 步 1 起生产编排默认不下发步进(默认 false/0),
              │    步进保留为应急 fallback]
              ├─ 4×Vanjee 点云: UDP 收包时刻（主机钟）
              │    └─ 可选设备时间: use_sensor_time（等 D1 判定，默认 false）
              │       [2026-12-02 注: 票 07 步 2 切换能力落地(timestamp_offset_sec
              │        可用), 步 4 用户授权翻转——left/right/rear=true(无offset,GM utc_offset 0),
              │        front 仍 false 待其自身证据]
              ├─ 7×GMSL 相机: 设备采集时刻（主机钟）──可选取;
              │    └─ 常数补偿 CAMERA_STAMP_OFFSET_NS（默认 0）
              ├─ 2×ARS408: now()（主机钟，周期快照发布时刻；spec 可选项"提前
              │    到 CAN 帧到达时刻"未做，挂账见 §6.4）
              ├─ 底盘 CAN: now()（主机钟，不动）
              └─ mcap 录包: 收包时刻（主机钟）
```

启动编排保证不跨步进：两个一键启动脚本无参数全启时 **INS 最先启动 → 授时门
放行 → 其余组件**（`src/eqm5_ins570d/tools/timesync_gate.sh`，stepped/converged/
timeout 三路径 + `--skip`）。terminals 版 INS 为 1 号标签，输出 tee 到
`sensor_logs/ins.log` 供门监看。

### 6.2 参数与开关一览（默认值 = 上线行为）

| 参数/开关 | 默认 | 作用 | 回滚方式 |
|---|---|---|---|
| `use_gps_time` | `true` | INS 消息用 GPS 时间打戳 | launch `use_gps_time:=false` |
| `sync_host_clock` | `false`（全启时启动脚本下发 `true`） | GPS 步进校主机钟 | `INS_SYNC_HOST_CLOCK=0` **（2026-12-02 票 07 步 1：全启已默认不下发——编排 launch `ins_sync_host_clock` 默认 false、`INS_SYNC_HOST_CLOCK` 默认 0，下发仅应急）** |
| `sync_step_threshold_ms` | `200` | 步进阈值 | — |
| `INS_SYNC_HOST_CLOCK` | `1` | 全启是否下发 sync_host_clock | `=0` **（2026-12-02 票 07 步 1：已落地默认 0）** |
| `TIMESYNC_GATE` | `wait` | 授时门（wait/skip） | `=skip` |
| `TIMESYNC_GATE_TIMEOUT_S` | `60` | 门超时告警放行 | — |
| `TIMESYNC_GATE_THRESHOLD_MS` | `200` | 门收敛阈值 | — |
| `TIMESYNC_GATE_SOURCE`（环境变量，v2 票 08） | `ins` | 门判据：`chrony`=等 GPSD/PPS refclock 锁定（`#* ` 行形态），默认 `ins` 保持 v1 | unset |
| `use_sensor_time`（雷达×4 yaml） | `false` | 雷达用包内设备时间 | 保持 false（D1 未判前勿动；判据升级见票 02）**（2026-12-02 票 07：步 2 切换能力已落地——`decoder.timestamp_offset_sec` 可用、clock_source 失锁告警已接；步 4 用户授权翻转——left/right/rear 三台已切 `true`（不配置 offset，GM utc_offset 0 下原生 UTC），front 保持 false 待其自身证据，「默认 false=上线行为」自此仅对 front 成立；仅 GM 声明回到 37 时才取 -37.0；回滚 = 已切 yaml 改回 false，重启驱动即生效，symlink-install）** |
| `CAMERA_STAMP_OFFSET_NS`（环境变量） | 未设(=0) | 相机戳整体平移(纳秒) | unset |
| chrony | ~~建议 disable~~ **已反转**（D2，§7.3）：GPSD+PPS 单源已部署（2026-11-06） | 见 §7 | 恢复备份 `chrony.conf.bak.*` |
| setcap CAP_SYS_TIME | ~~待部署~~ **已降级**（§7.3）：仅 fallback 需要 | — | — |

### 6.3 验证工具与基线

| 工具 | 用途 | 基线/结果 |
|---|---|---|
| 链路统计行（ins.log 每 5s） | `gps_stamp_fallback=0`、`gps_host_offset`、`sync_steps` | 常驻健康检查 |
| `tools/timesync_check.py` | lidar−IMU 快检 | 2026-10-26 实车：mean≈5ms/max≈10ms/无漂移 |
| `tools/timesync_report.py` | 全传感器单页 δ 报告（票 04） | 待授时后 ≥10min 录包定基线 |
| `camera_drive/tools/calib_camera_latency.py` | 相机延迟标定（票 03） | 10-22 包参考值见票 03（01/03/04/05≈−25ms 簇；**未采用**） |
| `nebula_vanjee/tools/lidar_clock_verdict.py` | D1 雷达时钟源判定（票 02） | **待上车抓包**，结论回填票 02 |
| `tools/timesync_gate.sh` + `test_*.sh` | 门离线测试（票 01） | 8+18 用例全过 |

### 6.4 待上车确认项（当前阻塞最终基线）

1. **D1** 雷达时钟源（票 02，抓包 → 判定 → 决定 use_sensor_time）；
2. **D2** chrony 停用（本手册第 0 步附，推荐 disable）；
3. **D3** setcap CAP_SYS_TIME 部署并重编后复查；
4. 授时后录 ≥10min 全传感器包 → `timesync_report.py` 出验收基线（spec 验收②③）
   → 回填本节与 spec；
5. CAN 进入/退出自动流程复验（与授时同场做，安全员在位）；
6. 毫米波打戳提前到 CAN 帧到达时刻（spec 可选低优先级，本轮未做，挂账于此；
   2026-10-29 换官方 ARS408 驱动后前提已变：RadarTracks 自带 header（接收端
   打戳），`/sensing/radar/can_raw` 也已录包，若要做可直接用 can_raw 帧时刻
   校核，无需再改发布链路）。

---

## 7. 方案 v2：CPLD 硬授时（目标架构，2026-11-05 定案）

> §1–§6 是 v1（INS 软件步进，已上车），其全部开关与回滚路径继续有效。
> §7 是 v2 目标架构：域控（GEACX1，TZTEK，Orin + Xilinx Spartan6 CPLD）内置
> 授时枢纽，用 **PPS 硬授时替代 200ms 软件步进**，并把雷达、相机一并拉进
> 同一时基。依据：GEACX1 用户手册 V1.3 p50–64 + 2026-11-05 车机实测 +
> grilling 定案（决策记录见各票 Comments）。
> **本轮（2026-11-05）只产文档与票，不动代码/配置。**

### 7.1 目标架构

```
INS570D（车标 GNSS，μs 级，唯一权威时源）
   │ PPS(TTL)  ──> J2 (PPS_IN2)
   │ GPRMC(RS232@115200) ──> D1 (RS232_RX_GPRMC_CON)
   ▼
 CPLD（时源三选一切换为"外部惯导"，官方脚本 510g_r3_0_external_time_service_RS232.py）
   ├─ 对内：GPRMC→gpsd + PPS→chrony 锁定主机钟（替代软件步进，ms~μs 级维持）
   ├─ 对外：PPS OUT(48Pin K2) + GPRMC(C1 RS232@9600 / E1/F1 RS485@9600)
   │        → Vanjee 雷达 PPS+NMEA 口（若有，问卷 B1，票 11）
   ├─ 对外：eno1 PTP grandmaster（PHC/onestep-sync 实测支持，雷达规格
   │        背书 760=PTP/gPTP、750=NTP/PTP）→ 雷达 PTP 主线（票 11）
   └─ 相机硬触发 + 上升沿锁存时间戳（10ns 级；SDK 已预留协议头
      cpld_protocol_v1.h，未启用，票 12）
```

**时源决策**：INS570D 为权威时源（§1 结论不变：车上唯一绝对时源）；域控内置
GPS 芯片（ATGM332D，蘑菇头天线）仅作台架调试与 ① 期软件栈验证的过渡源。

### 7.2 域控授时硬件要点（GEACX1 手册 V1.3 摘录 + 实测）

- **CPLD 时源三选一**，CPU 经 `/dev/ttyTHS1`@115200 协议切换：CPU 系统时间 /
  内置 GPS / 外部惯导（J2=PPS TTL，D1=GPRMC RS232@115200）。
- **PPS 时序**：脉宽 100ms、周期 1s，自振周期误差 ±2μs；GPRMC 在每个 PPS
  上升沿后 250ms 开始发送、500ms 内发完（经典 PPS+NMEA 对时窗口）。
- **失效保持**：第三方 PPS 丢失时 CPLD 按丢失前最后周期自振，恢复即对齐；
  GPRMC 时间戳字段缺失且状态为 V 时，CPLD 每秒自加累进。即短时 GNSS 丢失
  主机钟由 chrony 平滑维持，不会跳。
- **相机硬触发**：触发间隔/正脉宽/相位差独立可配，trig1 为基准；上升沿锁存
  时间戳，CPU 经 ttyTHS1 协议读回（须在一个触发周期内完成）。室外授时模式下
  触发时间戳的时间源 = GPS 卫星时间。
- **GPRMC 串口定案（2026-11-05 实测裁决，票 07）**：手册矛盾实测解——
  **GPRMC 在 `/dev/ttyTHS4`@9600**（实读 `$GPRMC,...,V,...,010120,...`），p51 表
  正确；p60/p64 的 ttyTHS1 指引与实际不符（ttyTHS1 是 cpld-test 配置口@115200，
  手册精读阶段的"出厂默认在 ttyTHS1 输出"推断**不成立**，以实测为准）。
  gpsd 配置：`device=/dev/ttyTHS4`@9600 + PPS 用 `/dev/pps1`。
- **室内 2020 坑实锤**：实测 GPRMC 状态 V + 日期停在 `010120`（时间字段实时走），
  与手册 p61"无信号从 2020-01-01 计时"一致——**授时门/chrony 接入必须校验
  状态位 A + 日期合理域**，否则室内联调会把主机钟拨回 2020。
- **PPS 内部链路定案（2026-11-05 实测，票 07）**：CPLD PPS → 专用 GPIO
  （c2f0000.gpio#4，Edge 中断 `pps.-1`）→ **`nvpps` 驱动 → `/dev/pps1`**
  （pps1 实测 1Hz、峰峰抖动 16μs、seq 连续；三串口 ldisc 全 0 排除 pps-ldisc
  假说；nvpps 同时服务于 mttcan CAN 硬件时间戳与 nvethernet PTP）。
  **域控内部 PPS 链路完全就绪，零接线零配置。**
  CPLD 当前模式 = 内置 GPS 无信号态；固件 Ve53 build 20220518。
- **硬触发配置与通道映射（2026-11-05 精读，票 12）**：配置语法
  `sudo tztek-jetson-tool-cpld-test -d /dev/ttyTHS1 -t4 -c8 -f30 -w1000 -o 0`
  （类型/通道/频率 Hz/脉宽 μs/相位偏移）；引脚↔外触发通道 G1=C4、H1=C5、
  J1=C8、K1=C7、A3=C6、B3=C5（H1/B3 重复疑笔误）；8 路 GMSL2 = v1~v8 =
  video0~video7。
- **时源切换实操序列（2026-11-05 公开核查，票 09）**：
  `sudo tztek-jetson-tool-cpld-test -d /dev/ttyTHS1 -t 3 -l 232 -b 9600`
  （切外部惯导授时）→ 重启 gpsd → 重启 chrony。飞书 python 脚本（缺失待索取）
  降为参数佐证，**"等脚本"阻塞解除**。参数完整语义在问卷 A2 一并索取。
- **PTP 侧能力（2026-11-05 实测+核查，票 11 主线）**：雷达网段主机口 eno1 自带
  PHC（ptp0），支持 hardware-transmit/receive + onestep-sync（gPTP 友好）；
  ptp1/2/3/5 = PCIe 四口网卡（eth0/1/2/4）；linuxptp（ptp4l/pmc）未装需自装。
  台架起步配置（社区公开，问卷 A7 问官方推荐）：`ptp4l -i eno1 -H -m
  --step_threshold=1` + `phc2sys -s CLOCK_REALTIME -c eno1 -w -E linreg
  -m -S 0.1`。雷达侧：760 规格背书 PTP/gPTP（**通信口 1000Base-T1 车载单对
  以太网，需媒体转换器，路径延迟测量含它**）、750=NTP/PTP（NTP 可作 chrony
  server 兜底，ms 级）；PPS+NMEA 未列入公开规格，降为并行问卷项；**必测包内
  timestamp 字段填充行为**（格式/epoch/精度）。
- **室内坑**：无 GNSS 信号时 `cgps` 时间从 2020-01-01 计时——授时门/验证
  必须校验 GPRMC 状态位 A 与时间合理域（复用毒帧门 L1 值域思路），否则室内
  联调会把主机钟拨回 2020。
- **车机实测（2026-11-05）**：chrony 4.2 active 但 6 源全公网 NTP（残差
  −11~−38ms，坐实 §6.2 D2 记录）；gpsd/cgps/gpsmon 未装；tztek 工具已齐
  （cpld-test-jx0 1.2 / cpld-get-info / gps-flash-atgm332d 2.0 /
  internal-trigger-camera 1.1），CPLD 固件 1.3；`/dev/pps0..5` 存在，其中
  **pps1（虚拟设备 `pps.-1`，mode 1151，疑似串口线路规程 PPS）每秒活跃
  assert（45000+）**——很可能 CPLD PPS 已物理进内核（串口 DCD 沿），
  物理来源需 sudo 定位（票 07）；nvidia 用户不在 dialout 组，
  ttyTHS0/1/4 不可访问（权限方案进票 07）；sudo 需密码。

### 7.3 相对 v1 的三个反转

| | v1（现行，§6） | v2（目标） |
|---|---|---|
| 主机钟源 | INS 软件步进（200ms 阈值） | CPLD PPS+GPRMC → gpsd+chrony 锁定 |
| chrony | 对公网 NTP（~30ms 残差），D2 建议 disable | **GPSD+PPS refclock 单源，禁公网 NTP**（D2 正式反转） |
| 授时门 | 等 ins.log 步进/收敛（票 01 实现） | 等 chrony 锁定（GPSD/PPS 源带 `*`，票 08 已离线开发：环境变量 `TIMESYNC_GATE_SOURCE=chrony` 启用，默认 `ins` 行为不变；判据限源名 GPSD/PPS，公网 NTP 带 `*` 不放行） |
| INS 步进 | `sync_host_clock=true` 全启下发 | **默认关，代码留作 fallback**（回滚开关沿用） |

**推导三点（随 v2 自动生效）**：
- L3 跳变守卫保留，角色从"保主机钟"变为"保 fallback 路径"；毒帧门 L1/L2
  不变（护 INS 话题戳）。毒帧对主机钟的威胁在 v2 下消失（步进不再管钟）。
- **D3 setcap 降级**为 fallback 专属，非阻塞项。
- **票 06**（INS GPS 打戳批量回退）上车复测照旧；分期②落地后其影响自动
  降级——主机钟已被 PPS 锁定，回退戳同样落在正确时基上。

### 7.4 分期（阻塞边见各票 Blocked by）

1. **① 主机钟软件栈**（票 07/08/10）：gpsd+chrony 单源配置、串口权限、
   pps1/ttyTHS 定位、授时门改造、步进退 fallback。用现有链路（CPLD 当前
   时源）验证 gpsd+chrony 全链路，不动接线。
2. **② INS 接线与 CPLD 时源切换**（票 09）：INS570D PPS/GPRMC 线束引出 →
   J2/D1 → cpld-test 切外部惯导源（`-t 3 -l 232`，公开实证序列；飞书脚本降为
   参数佐证）。
3. **③ 雷达/相机**（票 11/12）：雷达主线转 **PTP**（760 规格背书 + eno1 PHC
   onestep 实测，台架验证可先行），PPS+NMEA 降为并行问卷项；相机等 SDK
   答复（问卷 A4/A5）后定。

### 7.5 验收口径（2026-11-05 定案）

1. **过程**：`chronyc sources` 中 GPSD/PPS 源带 `*` 锁定标志；`chronyc tracking`
   无跳变告警。
2. **结果**：既有录包 + `tools/timesync_check.py` 快检不劣于现行基线
   （2026-10-26：lidar−IMU mean≈5ms/max≈10ms/无漂移）。**≥10min 正式 δ 基线
   （`timesync_report.py`）待有录包条件时回填**（2026-11-05 暂无录包条件）。
3. **回归**：INS selftest（2026-12-02 实测 183 项全过；旧文 136 过时）、授时门 `test_*.sh`、ARS408 selftest 全过。

### 7.6 待确认事实清单（与票的挂靠）

| 事实 | 现状 | 挂靠 |
|---|---|---|
| pps1 物理来源 | 疑似串口 ldisc PPS（手册 p63 dmesg 有 PPS 事件佐证），需 sudo 定位绑定 tty | 票 07 |
| GPRMC→CPU 串口归属 | 证据倾向 ttyTHS1（p46/60/64 + 默认输出截图）；p51 ttyTHS4 疑笔误/GPS 透传，上车复验 | 票 07 |
| CPLD 当前授时模式/固件 | 固件 **Ve53 build 20220518**（get-info 实测，deb 包 1.3）；出厂默认输出 GPRMC@ttyTHS1（V 态截图）；与工具兼容性待问 FAE（问卷 A5） | 票 07/09 |
| INS PPS/GPRMC 线束是否引出到域控侧 | 未知（v1 §4 记"PPS 没接线"） | 票 09 / 问卷 A1 |
| Vanjee 雷达外部授时 | **PTP 唯一路径（官方手册实锤）**：760A/750E 引脚表均无 PPS/串口授时引脚（PPS+NMEA 分支关闭）；包内自带时钟源字段（760A 3=PTP/4=gPTP，750E 默认 0x03=PTP）可直接验证同步状态；时间戳=Unix epoch 秒+纳秒、语义为周期内第一个点产生时刻；台架清单见票 11（含多雷达默认 IP 冲突改址、750E 状态枚举 PTP 值实测） | 票 11 |
| 相机 SDK CPLD 时间戳接口启用方式 | 触发配置语法/通道映射/video 映射已知（cpld-test）；仅剩 SDK 接口启用方式 + 固件兼容 + H1/B3 笔误确认 | 票 12 / 问卷 A4-A6 |

### 7.7 票索引（`.scratch/timesync/issues/`）

| 票 | 内容 | 依赖 |
|---|---|---|
| 07 | 主机钟授时软件栈（gpsd+chrony 单源+权限+串口定位） | 无 |
| 08 | 授时门改造：等 chrony 锁定 | 07 |
| 09 | INS 接线（J2/D1）与 CPLD 时源切换 | 07 |
| 10 | INS 软件步进退为 fallback | 08 |
| 11 | 雷达外部授时——PTP 主线 + PPS+NMEA 并行确认 | 无（问卷并行） |
| 12 | 相机 CPLD 触发时间戳（等厂家答复） | 问卷 |

问卷草稿：`.scratch/timesync/vendor-questionnaire-v2.md`（2026-11-05 修订版）。

### 7.8 回滚

- ① 期任一步出问题：恢复 chrony 公网 NTP 源配置（改前备份）；卸载/停 gpsd；
  门判据回退由 `TIMESYNC_GATE=skip` 兜底。
- INS 步进 fallback 本就是 v2 的回退路径：`INS_SYNC_HOST_CLOCK=1` +
  `TIMESYNC_GATE=wait` 即回到 v1 行为（§3 参数表）。
- ② 期切换后异常：官方脚本切回内置 GPS 或 CPU 授时源；拔 J2/D1 接线即
  物理回滚。
- 全程 §6.1 启动编排语义不变：INS 最先启动 → 门放行 → 其余组件。
