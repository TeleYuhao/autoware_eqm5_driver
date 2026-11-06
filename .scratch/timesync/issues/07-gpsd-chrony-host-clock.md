# 07: 主机钟授时软件栈（gpsd + chrony 单源）

**What to build:** 在车机上打通「CPLD → gpsd → chrony → 主机钟」授时链（v2 §7 分期①）。内容：① 装 gpsd 工具集（手册 `orin-gps-tools-v2.0`，含 cgps/gpsmon）；② chrony 源配置反转——删公网 NTP 源，改 GPSD + PPS refclock 单源（改前备份 `/etc/chrony/chrony.conf`，回滚见 §7.8）；③ 串口权限方案（nvidia 加 dialout 组或 udev 规则，当前 ttyTHS0/1/4 全 Permission denied）；④ 实测定案 GPRMC→CPU 串口归属（手册矛盾：p51 表写 ttyTHS4@9600，p60/p64 写 ttyTHS1@9600，`sudo cat` 各看一眼）；⑤ sudo 定位 pps1（虚拟设备 `pps.-1`，每秒活跃 assert）的物理来源，确认是否 CPLD PPS 经串口 DCD 进内核；⑥ `tztek-jetson-tool-cpld-get-info-510jx0` 查 CPLD 当前授时模式。

**Blocked by:** None

**Status:** ready-for-human

- [x] gpsd 装机，配置指向 ttyTHS4@9600（2026-11-05 实测定案）+ pps /dev/pps1
- [x] chrony.conf 改 GPSD+PPS 单源、公网 NTP 全删，改前已备份原文件（2026-11-06 执行，bak.20261106085912）
- [x] 串口权限方案落地：gpsd.service 以 root 运行（Ubuntu 默认），读 ttyTHS4 无需额外权限
- [x] pps1 物理来源有结论（nvpps + GPIO c2f0000#4，见 Comments 2026-11-05 第二轮）
- [x] CPLD 当前授时模式记录（内置 GPS 无信号态：GPRMC V + 日期 010120；固件 Ve53）
- [ ] `chronyc sources` 出现 GPSD 源；室外有天线时看到 `*` 锁定（refclock 行形态为 `#* GPSD`，注意非 NTP 的 `^*`）
- [ ] 串口监听验证 GPRMC 状态位为 A、时间合理（非 2020 室内坑，§7.2；待天线/INS 接入）

## Comments

**2026-11-05 grilling 定案（D2 正式反转）：** chrony 从"建议 disable"（§6.2）反转为授时链正式环节。车机实测：chrony 4.2 active、6 源全公网 NTP（残差 −11~−38ms）、gpsd 未装、tztek 工具齐全（cpld-test-jx0 1.2 / gps-flash-atgm332d 2.0 / internal-trigger-camera 1.1）、CPLD 固件 1.3、sudo 需密码。执行需交互式 sudo + 上车窗口；agent 可先在仓内备好 chrony.conf/gpsd 配置草稿与验证脚本。

**2026-11-05 手册精读补充（用户核查）：** 串口归属证据**倾向 ttyTHS1**——p46 cpld-test 用 `-d /dev/ttyTHS1`、p60 gpsd 配置、p64 排查截图实读出 `$GPRMC,004749.00,V,...010120...`（V=未定位，但证明**出厂默认即在 ttyTHS1 输出 GPRMC**）；p51 表的 ttyTHS4 疑笔误或为 CPU↔内置 GPS 透传通道。上车验证项保留但预期收窄——gpsd 可先按 ttyTHS1 配。A3：手册 p63 dmesg 截图证明内核有 PPS 事件（与本机 pps1 每秒活跃 assert 相互印证），绑定哪个 tty 仍需 sudo 定位。另：雷达口 eno1 带 PHC（ptp0，onestep-sync），linuxptp 未装——PTP 相关见票 11，与本票无阻塞。

**2026-11-05 公开资料核查补充（用户）：** 公开博客给出 TZTEK 平台授时实操序列：`sudo tztek-jetson-tool-cpld-test -d /dev/ttyTHS1 -t 3 -l 232 -b 9600`（惯导→域控授时切换）→ 重启 gpsd → 重启 chrony。即 gpsd/chrony 装好后重启二者的顺序也是标准步骤的一部分。本票执行时按此序列；`-t 3 -l 232 -b 9600` 的准确参数语义并入问卷 A2（请 TZTEK 给 cpld-test 完整参数文档）。

**2026-11-05 车机实测（sudo 第一轮）：** ① CPLD 固件实测 **Ve53 build 20220518**（get-info；此前记录的"1.3"是 deb 包版本，问卷 A5 已修正）；② `lsof /dev/ttyTHS1` 无占用者——gpsd 可直接用；③ `cat /dev/ttyTHS1@9600` 3 秒无数据——**GPRMC 数据流不在此口/此波特率**，待 ttyTHS4@9600 与 ttyTHS1@115200 扫描定案（PPS 沿走 DCD 引脚不需数据流，pps1 照跳，两者不矛盾）；④ pps1 周期采样 20s：平均 1000.0002ms、峰峰抖动 16μs、seq 连续无断——μs 级 1Hz PPS 已物理进内核。待办：ldisc 探测（TIOCGETD）定位 pps1 绑定串口、journal 兜底、串口扫描定 GPRMC 口。

**2026-11-05 车机实测（sudo 第二轮，侦察闭环）：** ① **GPRMC 口定案：`/dev/ttyTHS4`@9600**（实读 `$GPRMC,135105.00,V,...,010120,...`，秒沿实时跳；手册 p51 表正确，p60/p64 的 ttyTHS1 指引与实际不符）；② **室内 2020 坑实锤**：状态 V + 日期停在 010120（时间字段在走）——授时门/chrony 接入必须校验状态位 A + 日期合理域；③ **pps1 来源定案**：三串口 ldisc 全 0（排除 pps-ldisc），中断表/lsmod 揭示真实链路 = **CPLD PPS → 专用 GPIO（c2f0000.gpio#4，Edge 中断 `pps.-1`，计数持续增长）→ `nvpps` 驱动 → /dev/pps1**；nvpps 同时服务于 mttcan（CAN 硬件时间戳）与 nvethernet（PTP）——域控内部 PPS 链路完全就绪，gpsd/chrony 直接用 /dev/pps1，零接线零配置；④ CPLD 当前模式推断：内置 GPS 源且无信号（日期 010120 = 手册 p61"无信号从 2020-01-01 计时"特征）。**gpsd 配置参数齐备：device=/dev/ttyTHS4@9600，pps=/dev/pps1。**

**2026-11-05 gpsd 部署完成（分期① 软件栈落地）：** 部署脚本 `.scratch/timesync/tools/setup_gpsd.sh`（apt gpsd 3.22 + /etc/default/gpsd 原文件备份后重写，DEVICES=/dev/ttyTHS4，GPSD_OPTIONS=-n）。踩两个坑并修复：① **Ubuntu socket activation 坑**——`gpsd.socket`（systemd 持 2947）与手动 restart 的 `gpsd.service` 打架：service 先起收不到 fd，gpsd 进程空转（端口开/连接通/零数据）；`disable --now gpsd.socket` + restart service 后恢复（socket 与 service 常驻共存 = Debian 标准模式，warning 可忽略）。② **波特率残留坑**——串口扫描把 ttyTHS4 留在 115200，gpsd 沿用现有 termios 认不出协议；stop → `stty -F /dev/ttyTHS4 9600 raw` → start 后 gpsd 识别 `driver:"NMEA0183", bps:9600`。验证：`gpspipe -w -n 8` 稳定输出 TPV 每秒一条（mode=1 室内无定位，预期）。**chrony/主机钟未动**。剩余：chrony 单源切换（等室外/INS 有真时间源再做，室内锁不上且不动钟=安全）、状态 A 验证（待天线）。

**2026-11-05 上车工具包备齐（离线备好，下次上车直接跑）：** `.scratch/timesync/tools/` 三个脚本（bash -n 语法检查过）：
1. `setup_chrony_gpsd.sh` — chrony 单源部署：动态定位 nvpps 设备（按 sysfs name=pps.-1，不写死 pps1）→ 备份并重写 chrony.conf（SHM0 GPSD + PPS lock GPSD，删公网 NTP，makestep 0.1 3）→ 重启 → 即时体检。**室内锁不上 → 不动钟，安全**；真时间源到位自动生效。
2. `check_timesync.sh` — 一键体检（本票验收①口径的工具化）：gpsd 状态 / TPV 流 / GPRMC 原始帧（状态位+日期域判 2020 坑）/ PPS 秒沿（2.2s 计数）/ chrony 锁定，输出 PASS/WAIT/FAIL 结论。**下次上车先跑这个。**
3. `switch_cpld_source.sh` — 票 09 用：cpld-test `-t 3 -l 232 -b 9600` 切外部惯导源 → 重启 gpsd/chrony → 验证。带接线确认交互 + 实验性参数警示（问卷 A2）。

**下次上车测试流程：** ① `sudo bash .scratch/timesync/tools/check_timesync.sh`（预期 WAIT：链路通、室内无锁定）→ ② 室外/有信号再跑（预期 PASS：GPSD/PPS 带 *、状态 A）→ ③ 锁定验证通过后才跑 `setup_chrony_gpsd.sh` 做 chrony 单源接管 → ④ 全启行为本轮不变（INS 步进照旧），chrony 主导后再做票 08/10。

**2026-11-06 chrony 单源部署完成 + 体检脚本两 bug 修复（v2 主机钟授时持久化生效）：** ① `setup_chrony_gpsd.sh` 执行成功——动态定位 PPS=/dev/pps1，chrony.conf 重写（原配置备份 `/etc/chrony/chrony.conf.bak.20261106085912`），即时体检见 `#? GPSD/#? PPS`（refclock 挂载、Reach 0）、`Leap status: Not synchronised`——**室内无源不动钟，2020 毒时间在 refclock 层即被拒收，安全机制按设计工作**。② 首次跑 `check_timesync.sh` 暴露两个脚本 bug（非系统故障）：**TPV 判定窗口太短**（`-n 4` 前 3 条是握手报文，TPV 还没来）→ 改 `-n 8`；**原始帧抽查不通**（gpsd 排他打开 ttyTHS4，cat 二次 open EBUSY）→ 改从 `gpspipe -R`（raw passthrough）取帧。③ 修复后全链路自测：**3 PASS / 3 WAIT，零 FAIL**（TPV 5 条、GPRMC 帧样本正确解析出状态 V+日期 020120、PPS 秒沿走动、chrony 未锁），脚本无需 sudo 亦可运行。**至此主机钟 v2 硬授时配置已持久化：真 GNSS 信号到位后 chrony 自动锁定并校钟，无需再人工操作**；室内代价（D2 反转的已知结果）：无公网 NTP 兜底，主机钟自由漂移至首次锁定（~5ppm≈18ms/h），INS 软件步进照旧兜底。
