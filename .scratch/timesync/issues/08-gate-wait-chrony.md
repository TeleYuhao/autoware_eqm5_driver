# 08: 授时门改造——等 chrony 锁定

**What to build:** 授时门等待对象从 ins.log 步进/收敛（票 01 实现）改为 chrony 锁定状态。改造 4 处：① `src/eqm5_ins570d/tools/timesync_gate.sh`——新增/替换判据为 `chronyc tracking`/`chronyc sources`（GPSD/PPS 源带 `*` 且 leap 状态正常；保留 timeout 告警放行与 `--skip`，复用 `TIMESYNC_GATE*` 环境变量语义）；② 两个启动脚本的 `wait_timesync_gate` 包装（`start_all_sensors.sh`、`start_all_sensors_terminals.sh`）；③ `test_timesync_gate.sh` 测试桩换 chrony 桩（原 8 用例场景映射：锁定=stepped、未锁定假收敛防——如 GPS 状态 V 时 offset 假 0、超时、跳过）；④ 手册 §3/§7 与 AGENTS.md 授时门描述同步。注意处理与 INS 步进的共存：v2 期间步进可能仍在跑（票 10 未合前），门只看 chrony 不看 ins.log 字段。

**Blocked by:** 07

**Status:** ready-for-human

- [x] gate 判据换 chrony（三路径语义保持：锁定放行/超时告警放行/skip 直放；环境变量 `TIMESYNC_GATE_SOURCE` 模式开关，默认 ins 不变）
- [x] 启动脚本包装零改动（env 经 bash 透传；全启顺序不变由既有编排保证）
- [x] 离线测试（chrony 桩）全过 15/15，覆盖：GPSD 锁定/PPS 锁定/未锁超时/公网防误判/空源/skip/告警文案
- [ ] 实车 chrony 判据验证（有信号时 `TIMESYNC_GATE_SOURCE=chrony` 全启见 `reason=chrony_locked`）
- [x] 文档同步（方案 §7、AGENTS.md 授时编排条目、`docs/授时v2-部署与验证说明.md`）
- [ ] （另行开票）`test_startup_order.sh` 6 个既有失败排查（stash 基线证实与 chrony 改造无关）

## Comments

**2026-11-05 grilling 定案：** 门改造范围按 Explore 调查（4 处位置）；测试桩改造是最大工作量（原 8 用例基于假日志，需换 chronyc 命令桩）。

**2026-11-05 离线开发完成（模式开关式，默认行为不变）：** `timesync_gate.sh` 新增环境变量 **`TIMESYNC_GATE_SOURCE`**（默认 `ins` 保持 v1 行为不变；`=chrony` 启用 v2 判据）。chrony 模式不看 ins.log，改看 `chronyc -n sources`：**GPSD 或 PPS 源带 `*`（state=synced）→ `reason=chrony_locked` 放行**；判据限定源名匹配 `GPSD|PPS`（与 chrony.conf refid 对应），**公网 NTP 源即使带 `*` 也不放行**（防单源未部署/室内无 GNSS 时被误判——本机 chrony 正锁着 cloudflare，此防误判为硬需求）。超时告警放行与 `--skip` 语义保持。`test_timesync_gate.sh` 新增 7 个 chrony 桩用例（PATH 注入假 chronyc + FAKE_SOURCES 桩文件）：**15/15 全过**（用例 9-15：GPSD 锁定 / PPS 锁定 / 未锁超时 / 公网防误判 / 空源超时 / skip / 告警文案）。

**剩余（上车部分）：** ① 启动脚本包装不改（环境变量经 bash 天然透传，`export TIMESYNC_GATE_SOURCE=chrony` 后跑全启即可生效）；② `test_startup_order.sh` 沙箱集成回归跑批中；③ 文档同步（手册 §3/§7 已写 v2 门判据，AGENTS.md 授时编排条目待 chrony 主导后随票 10 一并更新）；④ chrony 判据的实车验证（默认 ins 不变，上车验 chrony 模式时显式开关）。

**2026-11-06 离线开发收尾：** ① 文档同步完成——AGENTS.md 授时编排条目已补 v2 门判据与工具包指引（v1 行为描述保留）；② `test_startup_order.sh` 沙箱回归 12 过 6 失败，**stash 基线对照（无本次 gate 改动）同为 12/6——6 个失败为既有问题，与 chrony 判据改造无关**（失败模式：仅 1/5 组件启动、首个 launch 非 INS、B1 未下发 sync_host_clock，疑沙箱桩与启动脚本现状的既有偏差，建议另行开票排查票 01 回归）。③ 本票离线可做部分全部完成，实车验证步骤见 `docs/授时v2-部署与验证说明.md` §4 第 4 步。

**2026-11-06 code-review 发现并修复（关键 bug）：** Spec 轴审查抓出门判据正则与真实 chrony 输出不匹配——GPSD/PPS 是 **refclock 源**，`chronyc sources` 行首 mode 字符为 `#`（锁定 `#* GPSD` / 未锁 `#? GPSD`），而原正则 `^\^\*` 只匹配 NTP server 形态（`^* `）→ 实车锁定后 `reason=chrony_locked` **永不触发**；且测试桩误用 NTP 形态 `^* GPSD`，把错误固化（15/15 假绿）。修复：gate 与 check_timesync 判据统一改为 `^.\* +(GPSD|PPS)`（首字符任意 + 第二字符 * + 源名限 GPSD|PPS，公网 NTP 防误判保持），并按票 08① 补 **leap 状态检查**（`chronyc tracking` Leap=Normal）；测试桩改用真实 refclock 形态 + 桩补 tracking 分支，**15/15 复跑通过**。同批修复：check_timesync §5 同口径正则；switch_cpld_source.sh 的 `cat ttyTHS4` 换 `gpspipe -R`（同步票 07 排他坑）；6 份 yaml 注释改中文（AGENTS.md 中文规则）；setup_chrony_gpsd.sh 措辞；票 07 checkbox 与说明文档/方案 §6.2 滞后同步。遗留 judgement call（有意不修，记录）：refid 约定（GPSD/PPS）散落 gate/体检/部署三处与 PPS 采样逻辑两处重复——scripts 按单文件自包含设计（便于 scp 上车独立运行），提取共享库破坏部署性；refid 约定已在说明文档 §5 参数速查表固定。
