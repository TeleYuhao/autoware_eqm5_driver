# 09: INS 接线（J2/D1）与 CPLD 时源切换

**What to build:** 把 CPLD 时源从当前模式切到外部惯导（INS570D）：① 确认 INS570D 线束中 PPS(TTL)/GPRMC(RS232) 是否引出到域控侧（v1 §4 记"PPS 没接线"，需查线束/问厂家，与问卷并行）；② 接线：INS PPS→J2（PPS_IN2，TTL）、INS GPRMC→D1（RS232_RX_GPRMC_CON，115200）；③ 时源切换：**优先用已装的 cpld-test 工具**——公开博客实证序列 `sudo tztek-jetson-tool-cpld-test -d /dev/ttyTHS1 -t 3 -l 232 -b 9600` → 重启 gpsd → 重启 chrony（2026-11-05 核查）；TZTEK 飞书 python 脚本（问卷 A1）降为可选参考/参数佐证；④ 验证：CPLD 输出 PPS 与 INS PPS 对齐（pps 设备 assert 与 INS GPRMC 秒对表）、`chronyc` 锁定后 `gps_host_offset` ≈0、室内外场景各验一遍失效保持（§7.2：PPS 丢失自振/恢复对齐）。

**Blocked by:** 07

**Status:** needs-info

- [ ] INS 线束 PPS/GPRMC 引出情况确认（实物查线或厂家答复）
- [ ] 接线完成（J2/D1），极性/电平核对（PPS TTL、GPRMC 232 电平）
- [ ] CPLD 切换为外部惯导源成功（cpld-get-info 或工具回读确认）
- [ ] chrony 锁定且时源换为 INS 后 δ 复测不劣化（§7.5 验收②口径）
- [ ] 失效保持两场景验证（拔 PPS 自振 / 回插对齐）

## Comments

**2026-11-05 grilling 定案：** 权威时源=INS570D（车上唯一绝对时源，§1 结论），内置 ATGM332D 仅台架调试。切换脚本与 CPLD-TEST 用法依赖 TZTEK 飞书文档（问卷项 a）。物理接线为人工操作，安全员在位。

**2026-11-05 手册精读补充（用户核查）：** ① A1 定案——飞书链接在手册中无内容（p57 "脚本文件如下："后缺失），脚本本体**必须向 TZTEK 索取**（问卷 A1），本票被此阻塞；② A5——手册仅写"需要配套固件"，无 1.3 与工具的兼容列表，问 FAE（问卷 A5）；③ 正面消息：p64 截图证明 CPLD 出厂默认即在 ttyTHS1 输出 GPRMC（V 态）——**07 期 gpsd 可用默认输出先联调全链路，不必等本票接线**；本票上线的关键增量是 PPS 硬信号 + 状态 A 的 GPRMC。

**2026-11-05 公开资料核查补充（用户）：** 飞书文档 ID 为内部标识，公开渠道无副本——A1 维持"必须索取"。但切换操作本身已由公开博客解锁（cpld-test `-t 3 -l 232 -b 9600`，见 What to build ③），**"等脚本"阻塞实质解除**——飞书脚本降级为参数佐证，票 09 剩余的真实前置只有：线束确认（①）+ 接线（②）+ 固件兼容确认（问卷 A5）。

**2026-11-05 上车工具就绪：** 切换脚本已备好 `.scratch/timesync/tools/switch_cpld_source.sh`（接线确认交互 → cpld-test `-t 3 -l 232 -b 9600` → 重启 gpsd/chrony → GPRMC/PPS/chrony 三项即时验证），bash -n 语法检查过。接线完成后直接跑，完整体检用同目录 `check_timesync.sh`。脚本内标注：参数为公开博客实证、语义待问卷 A2 确认（实验性）。

**2026-11-11 出车前机核（GAECX1 说明书对账）——结论：切换从未执行，CPLD 仍在出厂默认时源：**
- 切换未发生：bash history 无 cpld-test 切换执行（仅查过 cpld-get-info 版本）；本票五框全未勾；
  说明书飞书脚本（`510g_r3_0_external_time_service.py` + `_RS232.py`）不在机（A1 维持待索取，
  但命令语义已由说明书正文解开）
- 第三方 GPRMC 未到：gpsd（/dev/ttyTHS4）实收 `$GPRMC` = **V 态 + 日期 010120（2001-01-01）+
  秒字段每秒自增**——即说明书 p56 明文的"CPLD 自维护时间戳每秒累加 1 次"回退行为；与 p64
  截图出厂默认态一致
- PPS 侧在位：pps1（name=pps.-1）1Hz 活脉冲（复测 2.5s +3 次，末次 assert 与当秒对表）——
  符合说明书 p55"PPS 丢失时保持自振"；pps0（name=ktimer）疑为内核模拟源不计；chrony
  GPSD/PPS 源存在但 Reach=0 `?`、Reference ID 00000000——v2 门不放行是**正确行为**（室内无有效 GPRMC）
- **⚠️ 参数冲突（问卷 A2 部分答案）：** 说明书 p56/p57 明文——外部惯导 RS232 GPRMC 切换后
  **默认 115200bps，切 9600 需额外协议码下发**；而本票脚本沿用博客序列 `-b 9600`。INS570D
  实测 115200（88B@100Hz）→ 按说明书应保持 115200，**跑脚本前必须先定 -b 参数**，勿直接执行
- 引脚信息与本票接线方案一致：D1=RS232_RX_GPRMC_CON（232 电平）、J2=PPS_IN2（TTL，默认接收惯导 PPS）
- **出车影响：无**——今日出车授时门走默认 v1（ins.log 软件步进），不依赖 CPLD/chrony；
  本票仍是车测增量项（PPS 硬信号 + 状态 A GPRMC），等①接线确认 + 上述波特率定案后执行
