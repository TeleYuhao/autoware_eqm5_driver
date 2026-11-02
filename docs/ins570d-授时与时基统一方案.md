# INS570D 授时与时基统一方案（上车执行手册）

> 2026-10-26 制定。配套代码：本仓库 main 分支（含 GPS 打戳 + δ 测量 + 步进授时）。
> 执行人上车按顺序做即可，全程预计 30~60 分钟（不含部署）。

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
| `INS_SYNC_HOST_CLOCK` | `1` | 一键启动全启时下发 `sync_host_clock`（0=不下发，回滚） |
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
              ├─ 4×Vanjee 点云: UDP 收包时刻（主机钟）
              │    └─ 可选设备时间: use_sensor_time（等 D1 判定，默认 false）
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
| `sync_host_clock` | `false`（全启时启动脚本下发 `true`） | GPS 步进校主机钟 | `INS_SYNC_HOST_CLOCK=0` |
| `sync_step_threshold_ms` | `200` | 步进阈值 | — |
| `INS_SYNC_HOST_CLOCK` | `1` | 全启是否下发 sync_host_clock | `=0` |
| `TIMESYNC_GATE` | `wait` | 授时门（wait/skip） | `=skip` |
| `TIMESYNC_GATE_TIMEOUT_S` | `60` | 门超时告警放行 | — |
| `TIMESYNC_GATE_THRESHOLD_MS` | `200` | 门收敛阈值 | — |
| `use_sensor_time`（雷达×4 yaml） | `false` | 雷达用包内设备时间 | 保持 false（D1 未判前勿动） |
| `CAMERA_STAMP_OFFSET_NS`（环境变量） | 未设(=0) | 相机戳整体平移(纳秒) | unset |
| chrony | **建议 disable**（D2 待上车确认） | 公网 NTP 与步进共存策略 | `systemctl enable --now chrony` |
| setcap CAP_SYS_TIME | **待部署**（D3 待上车确认） | 非 root 步进权限 | — |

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
