# 10: INS 软件步进退为 fallback

**What to build:** v1 软件步进（`sync_host_clock`）从默认路径退为 fallback：① 两个一键启动脚本不再默认下发 `INS_SYNC_HOST_CLOCK=1`（改为 0 或删除下发逻辑），`TIMESYNC_GATE` 判据已换 chrony（票 08）后此改动才生效；② `ins570d_node` 的步进代码**保留不删**（`sync_host_clock` 参数、L3 守卫、δ 测量全部保留，作为 chrony 失效时的手动回退路径）；③ 文档同步：§3 参数表默认值更新（`INS_SYNC_HOST_CLOCK` 默认 0）、§7.3 反转表落地确认；④ selftest 回归（T9 GPS 换算等 136 项）确认代码保留无破坏。

**Blocked by:** 08

**Status:** ready-for-agent

- [x] 启动脚本默认不下发 sync_host_clock=true —— 2026-12-02 已落地（票 07 步 1）：`start_all_sensors_terminals.sh` `INS_SYNC_HOST_CLOCK` 默认 0（:45），`eqm5_all.launch.py` / `eqm5_all_rgb8.launch.py` `ins_sync_host_clock` 默认 false；`test_startup_order.sh` A1 断言已翻转为「全启不出现 `sync_host_clock:=true`」
- [x] 步进代码路径保留，`INS_SYNC_HOST_CLOCK=1` 手动开启仍可用（回归验证） —— 2026-12-02：`ins570d_node.cpp` 步进代码未删（票 07 步 1 只改编排默认，未触节点代码）；selftest 回归过（见下条）。注：`INS_SYNC_HOST_CLOCK=1` 端到端步进未单独实测，开启规程 = 保授时门 + 先停其余传感器防跨步进
- [x] selftest 136 项全过 —— 2026-12-02：票面「136 项」已过时，**以实测为准**——12-02 门控实测 INS selftest 退出码 0、启动顺序沙箱退出码 0（12-02 本会话复跑同结果：`bash src/eqm5_ins570d/selftest.sh` = 183 passed / 0 failed、`bash src/eqm5_ins570d/tools/test_startup_order.sh` = 12 通过 / 0 失败）
- [x] D3 setcap 降级说明写入文档（仅 fallback 需要） —— 授时方案文档 §6.2 已有「setcap CAP_SYS_TIME ~~待部署~~ **已降级**（§7.3）：仅 fallback 需要」行
- [x] §3 参数表与 §7.3 同步 —— 2026-12-02 票 07 步 6：§3 参数速查 `INS_SYNC_HOST_CLOCK` 行加注「已落地默认 0/不下发，步进仅应急」，§6.2 两行（`sync_host_clock`/`INS_SYNC_HOST_CLOCK`）同步加注；§7.3 反转表「INS 步进默认关留 fallback」行即目标态，落地事实由 §3 注 + 文档顶部状态注承载

## Comments

**2026-12-02 翻转注记（票 07 步 4，本票范围外事实同步）：** 同日用户授权雷达侧翻转——left/right/rear 三台 Vanjee yaml 已切 `use_sensor_time: true` + `timestamp_offset_sec: -37.0`（front 仍 false：疑似故障、未上电、无自身证据），依据与门控记录见 autoware_eqm5 仓票 07 Comments「12-02 翻转与更正记录」。**本票范围（INS 步进 fallback）不受影响**：步进仍默认不下发、代码保留应急、门判据与 `TIMESYNC_GATE_SOURCE` 默认均不变。同批加固的「时间尺度合理性门」落在雷达 wrapper（use_sensor_time=true 时换算后帧时戳与主机钟相差超 5 秒即 5s 节流 ERROR，`VANJEE_STAMP_SCALE_GATE_NS`；只报不纠正、不回退、不丢帧），与 INS 步进路径无涉；帧相位扫动实测（rear 760A 帧周期 99.950ms 相对 750E 100.000ms 相位 ±50ms 匀速扫动）属雷达侧事实，记录于本仓票 11 与 autoware_eqm5 仓票 07，与本票无涉。

**2026-12-02 落地注记（票 07 步 1/步 6）：** ①生产编排默认不下发步进已落地——bringup 两 launch 默认 `ins_sync_host_clock:=false`、terminals 脚本默认 `INS_SYNC_HOST_CLOCK=0`、沙箱断言翻转，门控三项（launch -s 默认值、INS selftest、启动顺序沙箱）全过；文档已同步（README 数据链可用性模式/应急恢复步进两条分写、AGENTS.md 授时编排段、GLOSSARY 软件步进词条、INS README 参数表与时间戳节、授时方案文档 §3/§6.2/§6.1 流程图加注+顶部状态注、授时 v2 说明 ：89 行）。②「Blocked by: 08」口径更新：默认不下发的落地不依赖票 08 门判据切换（v1 δ 收敛判据不依赖步进行，门走 converged/timeout 路径照常放行）；`TIMESYNC_GATE_SOURCE=chrony` 默认仍 `ins`（票 08 范围不变）。

**2026-11-05 grilling 定案：** 步进与 chrony 不能同时管钟（拉锯见手册 §4 :140-144 与票 06 讨论）；v2 下 chrony 主、步进退 fallback。推导结论：L3 守卫保留（转为护 fallback 路径），毒帧对主机钟的威胁消失；票 06（INS GPS 打戳回退）影响在票 09 落地后自动降级（主机钟已锁，回退戳亦准）。
