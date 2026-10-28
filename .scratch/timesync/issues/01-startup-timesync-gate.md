# 01: 一键启动授时编排

**What to build:** `./start_all_sensors.sh` 无参数全启时，INS 组件最先启动；新增"授时完成门"——在启动其余组件前等待 INS 步进授时完成（观测链路日志出现步进记录或主机−GPS 偏差收敛），超时（默认 60s）告警放行不阻塞出车；提供显式开关跳过该门（默认走门）。同步更新授时执行手册：CAP_SYS_TIME 的 setcap 标准部署步骤、chrony 处置建议（D2/D3 结论未定时按推荐默认写并标注待上车确认）。

**Blocked by:** None（可立即开始）

**Status:** done

- [x] 全启时 INS 最先启动，其余组件在授时门放行后才启动（启动日志可证明顺序）
- [x] 门逻辑对注入的假日志三条路径行为正确：步进完成放行 / 超时告警放行 / 跳过开关直接放行
- [x] 跳过门的开关默认关闭（默认走门），开启后完全绕过等待
- [x] 手册新增 setcap 与 chrony 处置章节（含 D2/D3 决策项引用）
- [x] 各组件单独启动用法（如 `./start_all_sensors.sh ins`）行为不变

## Comments

**2026-10-28 实现（timesync 集成分支）：**

- 覆盖**两个**一键启动脚本（用户日常用 `start_all_sensors_terminals.sh`，
  `start_all_sensors.sh` 为 SSH 场景，编排逻辑一致）：
  - 无参数全启：INS 最先（terminals 脚本中 INS 升为 1 号标签，输出 tee 到
    `sensor_logs/ins.log` 供门监看）→ 授时门 → 相机/激光/毫米波/底盘；
  - 授时门 `src/eqm5_ins570d/tools/timesync_gate.sh`：stepped（出现步进记录）/
    converged（连续两帧链路统计 fps>1 且 fallback 不增 且 |δ|≤阈值，防 GPS
    未定位时 offset=+0.0ms 假收敛）/ timeout（告警放行）三路径 + `--skip`；
  - 开关：`TIMESYNC_GATE=wait|skip`（默认 wait）、`TIMESYNC_GATE_TIMEOUT_S=60`、
    `TIMESYNC_GATE_THRESHOLD_MS=200`、`INS_SYNC_HOST_CLOCK=1`（全启下发
    sync_host_clock；`=0 TIMESYNC_GATE=skip` 完全回滚旧启动行为）；
  - 单独启动某组件（含 `ins`）不走门、不下发 sync_host_clock，行为不变。
- 离线测试（无硬件/无 X 桌面）：
  - `test_timesync_gate.sh` 假日志 8 用例全过（三路径 + 防假收敛×2 + 告警文案）；
  - `test_startup_order.sh` 沙箱集成 18 用例全过（桩替换 ros2/gnome-terminal/
    sudo/ip/tztek；两脚本 × {收敛/跳过/超时告警/单独启动}，断言启动顺序与
    门 reason；连跑两轮稳定）。
- 手册：新增"第 0 步附：一次性部署"（setcap CAP_SYS_TIME 标准步骤 + 重编丢失
  提醒 + chrony 推荐停用，D2/D3 标注待上车确认）；§3 参数速查补 4 个环境变量。
- **实车复验建议**：冷启动直接 `./start_all_sensors_terminals.sh`，看终端输出
  `reason=stepped/converged` 后其余标签才开；顺手 `getcap` 复查 setcap 存活。
