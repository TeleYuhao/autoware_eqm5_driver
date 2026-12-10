# 01: INS 二进制口上电 ~11 分钟后进入间歇乱码模式（"60Hz"现象）+ NMEA 口瞬态死亡

**What to fix:** INS570D 二进制口（/dev/ttysWK1，WK2124 SPI 四串口扩展芯片）在每次上电后
~11-13 分钟进入「1.05s 周期间歇乱码」模式：串口字节流保持满带宽（~8760B/s）但 ~40% 窗口
解出的全是波特率失配签名垃圾（46% 字节为 0x00），驱动只能解析出 ~60fps（用户报告的
"挂上 autoware 后 IMU 只有 60Hz"即此现象，Autoware 无辜，纯时间耦合）。同时 INS 的
NMEA 口（ttyTHS4，原生 UART，不经 WK2124）在每次会话启动的电流瞬态窗口内静默死亡
（2026-11-16 两次实测：驱动 open 后 +3.3s / 相机节点初始化窗口）。两者均闩死至整机断电。

**Blocked by:** 无

**Status:** **fixed（2026-11-16）**——根因：2026-11-05 将硬件触发频率 30→10Hz，CPLD 不接受
10Hz 配置→触发域病态（无限重试+PWM 毛刺）→ 相机采集崩（VI 复位风暴）+ INS 二进制口
间歇乱码（"60Hz"）+ NMEA 口闩锁死亡。修复：缺省恢复 trig_fps=30（传感器 30fps 采集，
发布仍 fps_cap:=10 限流），另备 hb_j5dev_freerun.json（trigger_mode=0）应急变体。

- [x] 根因定罪 + 修复落地（见下方对照矩阵与 Comments）
- [x] `camera.launch.py` 新增 `config_path` 透传 + `hb_j5dev_freerun.json` 应急变体
- [x] 缺省 `hb_j5dev.json` 恢复 trig_fps=30 / 传感器 fps=30（7 路）
- [x] ~~下次断电补验：30Hz 触发的相机初始化是否仍杀 NMEA 口~~（12-07 实车已答：**tm30
      照杀**——13:06 相机 init 后 chrony GPS/NMEA 双源 Reach=0，gpsd ttyTHS4 无 TPV 流，
      见 Comments 12-07）
- [x] ~~残余观察：30Hz 触发下 INS 仍有 ~1% 轻微软化与偶发瞬跌，实车复验~~（12-07 实车
      已答：**tm30 实车不是 ~1% 软化，是完整 60fps 劣化且闩死**——停相机不恢复、驱动重开
      不恢复，仅断电恢复，见 Comments 12-07；台架矩阵 tm30=健康 行对实车不成立）
- [ ] 工单 ①：TZTEK——CPLD 支持哪些触发频率？10Hz 配置被拒时为何无限重试+干扰共存
      设备而非报错退出？（原 VI 复位风暴问题随 10Hz 废弃自动消解）
- [ ] 工单 ②：导远——NMEA 口被相机初始化瞬态打死（+5s），静默停流仅断电恢复；期间
      GNSS 解算与 tow 全程健康（RTK 固定解 50，tow 严格 10.0ms 步进）
- [ ] Fix B 驱动加固（独立小票）：`maybe_sync_clock` 只在新鲜帧上评估，防批读延迟假
      偏差步进主机钟（sync_steps 乒乓 ±0.2~0.3s ×23；内核钟本身健康 +5.7ppm）
- [ ] 长期方案评估：INS 迁 Jetson 原生 UART + 独立供电，与相机触发域电气解耦

- [x] E-next-1 相机脱罪实验：sensors_all（无相机）+ Autoware 全栈 → **22 分钟稳定
      100.00Hz、NMEA 全程存活** → 相机定罪、Autoware 彻底脱罪
- [x] 注射实验：单独起 `ros2 launch eqm5_camera camera.launch.py` → **+5s NMEA 口死**、
      **+1~3min IMU 开始滑坡**（VI 错误=0，排除复位风暴）；11:55:46 停相机 →
      **+33s 完全恢复 100.00Hz**（劣化是相机「维持」的，非闩锁）；NMEA 不复活（真闩锁）
- [ ] 工单 ①：TZTEK——相机 SDK `hb_pwm`/CPLD 串口（ttyTHS1）通信失败时的初始化+重试
      活动产生电气扰动，令共存的 INS570D 二进制口（WK2124/SPI2）链路间歇乱码、NMEA 口
      （ttyTHS4）永久停流；附：台架相机未接时 VI 通道 2.5s 超时复位死循环（27 分钟
      1.1 万次，独立问题）。**需厂家答复：实车 CPLD 正常响应时是否仍有扰动**
- [ ] 工单 ②：导远——NMEA 口被相机初始化瞬态打死（+5s），静默停流仅断电恢复；期间
      GNSS 解算与 tow 全程健康（RTK 固定解 50，tow 严格 10.0ms 步进）
- [ ] Fix B 驱动加固（独立小票）：`maybe_sync_clock` 只在新鲜帧上评估（本次 read 返回后
      首帧且 buffered==0），防批读延迟假偏差步进主机钟（本次实测 sync_steps 乒乓 ±0.2~0.3s
      ×23 次；内核钟本身健康 +5.7ppm）
- [ ] 长期方案评估：INS 迁 Jetson 原生 UART（ttyTHS 系带 DMA）+ 独立供电，与相机
      CPLD/PWM 域电气隔离
- [x] **修复机制落地（2026-11-16）**：`camera.launch.py` 新增 `config_path` 透传 +
      `config/hb_j5dev_freerun.json`（trigger_mode=0 自由运行变体）。台架/无 CPLD 场景：
      `ros2 launch eqm5_camera camera.launch.py config_path:=$(ros2 pkg prefix
      eqm5_camera)/share/eqm5_camera/config/hb_j5dev_freerun.json` —— 实测相机+INS 共存
      IMU 稳定 100Hz（trigger_mode=1 时 SDK 驱动 PWM 触发输出才是扰动源；CPLD 查询
      重试本身无害，tm=0 下报错照旧但 IMU 健康）。缺省行为不变（空=硬件触发 hb_j5dev.json，
      供实车时戳同步场景），实车根治仍依赖工单①
- [ ] 下次断电补验：trigger_mode=0 起相机后 NMEA 口是否存活（+5s 杀手是否同为 PWM
      初始化瞬态；本 boot NMEA 已死无法复验）
- [ ] 临时操作规程：不用相机的采集场景一律 sensors_all（本就除相机）；需相机+INS 同开
      的场景在工单①闭环前接受 IMU 劣化风险，或相机起后手动观察 link 行

## 机理（终版，2026-11-16 注射实验闭环）

```
相机节点启动 → hb_pwm/CPLD 初始化瞬态（ttyTHS1）
   ├─ +5s 内：INS NMEA 口（ttyTHS4）静默死亡 —— 真闩锁，仅断电恢复（设备侧缺陷）
   └─ CPLD 通信失败（台架无响应）→ ~1-2s 周期重试 + PWM 活动 = 持续电气扰动
        → WK2124↔INS 二进制链路被压在容限边缘（健康期 xor_fail 每分钟 2~4 个缓滴）
        → 数分钟内进入 1.05s 周期间歇乱码模式（满带宽、46% 字节为 0x00/0xff 失配垃圾
          → 驱动仅解析出 ~60fps）
        → **停相机后 33s 内完全恢复**（维持性，非闩锁——旧会话"必须断电"的错觉
          源于所有"不解闩"测试时相机都还活着）
```

注：相机 VI 复位风暴（未接相机的通道 2.5s 超时死循环）与本案无关——注射实验
VI=0 依然劣化；它是台架相机未接的独立问题，工单①顺带报。

时间线（2026-11-16 两会话实测，劣化点均为上电后 ~11-13 分钟）：

| 会话 | 上电 | 串口 open | NMEA 死 | 二进制口劣化 | 签名 |
|---|---|---|---|---|---|
| 上午 | ~09:32 | 09:37:53 | 09:36:16（宿主会话 open+~30s） | 09:43:05 | 63B 乱帧累积/xor/impl 增长 |
| 下午 | ~10:50 | 10:52:19.9 | 10:52:23（+3.3s） | 11:03:30 | 同上，raw 抓取定案 |

## 关键证据（防后人重查）

1. **raw 字节层定案**（`~/bench/ins_raw_capture.sh`）：劣化态 30s 收 262,784B=8,760B/s
   ≈满带宽 99.5%，但帧头 BD DB 0B 仅 61.1/s；46% 字节为 0x00、含大量 0xff——
   **UART 波特率失配/线路毛刺解码签名**。乱码窗夹在有效帧流之间（30 个 2~5KB 段）。
   「停顿窗」不是静默，是乱码窗。
2. **设备大概率一直在正常发帧**：GPS 戳跨窗无缝续 10.0ms 步进（1189 帧直方图 1159×
   10.0ms 精确）；GNSS/RTK/tow 全程健康。
3. **错误结论的更正记录**：IRQ 145 互相关（黑窗 27/s vs 正常 193/s）曾被解读为
   「设备停发」——被 raw 抓取推翻（字节在流）。教训：**IRQ 率≠线路流量**（电平保持/
   计数塌陷），定案必须以原始字节为准。
4. **主机侧全链路排除**：读进程（30s 零 D 态，4.5% CPU）、wk2xxx 内核线程（25s 零
   >50ms 运行间隙，~2.7kHz 轮询）、内存（37Gi 空闲零分配失败）、RT 优先级（wk2xxx
   FF50 无更高用户态 RT）、SPI 总线（spi2 仅 WK2124 一设备）、端口持有者（特权
   --pid=host 看门狗确认全程仅 ins570d）、ModemManager（disabled）、gpsd（读 ttyTHS4）。
5. **闩锁四次复验**：SIGSTOP 全部 57 个 Autoware 进程 ✗ / Autoware 全栈优雅关闭 ✗ /
   驱动进程重启 ✗ / 断电 ✅。
6. **"挂 Autoware 触发"证伪**：下午会话纯传感器空闲态（无 Autoware、GPU 小测试结束
   5 分钟后）于 11:03:30 自然劣化。用户历史观察（重启→挂 Autoware→掉 60Hz）为时间
   耦合假象：每次都在自毁窗口内挂载，且从未观测超过 10 分钟。
7. **相机 VI 风暴**：journalctl -k 自相机 init 起 `tegra-camrtc-capture-vi uncorr_err:
   request timed out after 2500ms → err_rec reset` 持续循环（27 分钟 11,511 次，~7/s，
   ~3s 周期）——与 INS 1.05s 周期不同拍，定位为"踢入病态的扰动环境基线"而非逐拍触发器。
   台架相机疑似未接全（多通道并发超时，待确认）。
8. **wk2xxx 驱动内部行为**：内核日志暴露 `wk2xxx_termios!!---freq:16000000,baudrate:
   115200,baud1:0,baud0:7,pres:b`（16MHz 基准时钟）；11:17:45 出现一次无用户态 open
   的内部 termios 重编程（驱动自带恢复/看门狗路径）。驱动为闭源 .ko（TZTEK 固件树
   `modules/5.15.148-tegra/kernel/drivers/spi/wk2xxx_spi.ko`，无源码）。

## 观测与复现工具（~/bench/，2026-11-16 归置）

- `ins_probe.sh`——link fps + gpsd TPV 存活 + chrony Reach 一屏看
- `ins_raw_capture.sh`——独占式原始字节抓取（先停驱动），100ms 桶时间线 + 帧头率 + 带宽
- `wk_port_watchdog.sh [秒]`——特权容器监视 ttysWK1 全系统持有者（变化打点）
- `gpu_spike_test.sh`——GPU 尖峰触发测试（已修：模型取 >50MB 最大者；首版误用 34MB
  红绿灯小模型无效——教训：验证负载真实生效须带 tegrastats 同步观测）
- `dds_storm_test.sh`——DDS discovery 风暴测试（本轮未用到，留档）
- 判读要点：`link:` 行 fps/xor_fail/implausible/63B 计数；劣化签名=63B 累积+xor 缓滴
  加速+fps 塌到 50-65

## 关联

- NMEA 口死亡直接阻塞授时 v2（chrony GPSD/PPS 源 Reach=0）→ `.scratch/timesync/`
  的 Fix A（chrony 修复）在设备问题解决前不可推进
- 健康期与毒帧门口径的关系：本现象的 implausible(hp_range/week_range) 来自乱码窗边界的
  误码逃逸，与 `.scratch/ins-poison-frames/` 的 L1/L2 门是"症"与"药"关系，门行为正常
- 相机 VI 风暴若定罪，另立相机子票（bench 相机连接状态与 VI 错误循环）

## 配置对照矩阵（2026-11-16 实测，台架 7 相机在位）

| 配置 | CPLD | 相机采集 | IMU | 备注 |
|---|---|---|---|---|
| 触发 10Hz（11-05~11-16 期间的缺省） | ❌ 拒绝→无限重试 | ❌ VI 复位风暴 | ❌ 持续 60Hz | 一切祸源 |
| **触发 30Hz（原始设计，已恢复为缺省）** | ✅ 零错误 | ✅ 7 路 30fps | ✅ 98.7~100（~1% 软化+偶发瞬跌） | 发布 fps_cap:=10 |
| freerun（trigger_mode=0，应急变体） | 查询失败但无害 | ✅ 自由运行 | ✅ 完全干净 | 丢硬件触发同步 |

## Comments

**2026-11-16 终章（用户推测定罪 + 修复落地）：**

- 用户推测「触发频率改动是祸源」→ git 考古（1fdc81b/1287524/b1fb22e：trig_fps
  10→15→10，11-05 用户决策 15→10；更早原始形态=触发 30+发布限流 10）→ trig30 变体
  实验直接验证：CPLD 零错误、7 路 1920×1080@30fps MIPI 正常初始化、IMU 恢复健康
- 修复执行：缺省 `hb_j5dev.json` trig_fps=30/传感器 fps=30（发布仍靠 launch
  `fps_cap:=10`，10.04Hz 实测）；`hb_j5dev_freerun.json` 应急变体；`camera.launch.py`
  `config_path` 透传（缺省行为不变）；install 已刷新（colcon 不清孤儿文件，trig30
  临时变体已手删）
- 终态验证：缺省配置裸起 `ros2 launch eqm5_camera camera.launch.py` → IMU 99.97Hz +
  相机 10.04Hz + Autoware 全栈共存
- 本票诊断方法论存档：①掉帧判层第一件事跑 `~/bench/ins_raw_capture.sh` 看原始字节
  （"停顿"可能是乱码窗而非静默，IRQ 推断不可靠）②"闩锁"结论必须先排除环境维持源
  （本例相机风暴）③改触发/时序类配置须回归验证共存传感器（本例 11-05 改动无回归）

**2026-11-16 下午终局实验（定罪）：**

- 断电重启 → `sensors_all.launch.xml`（无相机）+ Autoware 全栈 → **22 分钟稳定
  100.00Hz（std 1-2ms）+ NMEA 全程存活**（守候监视器每分钟活体采样，`/tmp/no_camera_watch.log` 模式）
- 11:50:54 注射 `ros2 launch eqm5_camera camera.launch.py`（其余不动）：
  - +5s NMEA 死（TPV 冻结 03:50:59）
  - +1~3min IMU 滑坡（94.1/87.8/96.0fps，20s 包指纹=早期形态：10 停顿共 0.98s/21.5s）
  - **VI 错误全程 = 0** → 复位风暴脱罪；相机节点 fd 审计：持有 **/dev/ttyTHS1**（fd19，
    与 `hb_pwm requestCpld Uart_readn fd:19` 报错吻合），CPLD 重试 ~1-2s 周期
- 11:55:46 停相机 → 监视器 +33s 起连续 99.98/100.00/99.997Hz 完全恢复；NMEA 不复活
- 由此修正三个中间结论：①「闩锁」实为「相机维持」；②「驱动 open 杀 NMEA」实为
  「相机初始化杀 NMEA」（本次 open 后 22 分钟 NMEA 健活）；③「VI 风暴触发」脱罪
- 待确认（工单①关键问题）：实车 CPLD 正常响应时相机是否仍产生扰动？用户原报场景
  （台架/实车）与 CPLD 状态需在对厂家工单前补记

**2026-11-16 诊断会话（ZCode + 用户实机协作）：**

- 用户报告"挂上 Autoware 后 IMU 60Hz"，多轮判别实验（SIGSTOP 二分、原始字节抓取、
  时间线对齐）后定案为上电 ~11 分钟链路间歇乱码，Autoware 无辜
- 关键转折：用户两次方向修正均正确——"不是性能吃满"（实测 load 有富余）、"先抓原始
  数据"（推翻 IRQ 停发误判）
- 原始抓取需独占端口（双读者互偷字节）；抓取后用原 params 文件 + 重映射 ros2 run
  恢复驱动（命令在 ins_raw_capture.sh 尾注）
- 劣化窗口内 0 字节桶仅 8%（字节持续到达），所谓 400ms "停顿" 实为乱码窗——
  后续任何人诊断此链路，第一步跑 ins_raw_capture.sh，不要信任何间接推断

**2026-12-07 实车复现（tm30 闩死形态，ZCode + 用户实车协作）：**

- 用户报"组合导航只有 60Hz"复现。当日形态差量：上午 `sensors_all`（无相机）INS
  99.7~100.2fps / 63B=0 / xor=0 全健康（11:41、12:03 两次运行实证，末健康帧
  13:03:58）；13:06 改起 `eqm5_all`（带相机），**INS 首个 5s 窗口即 60.6fps、
  63B 乱帧从第 1 帧累积**（相机 init 13:06:20-28，与驱动开端口同刻）。
- **配置无罪排除**：`hb_j5dev.json` 源=install 软链一致且 `trig_fps:[30]`；rt_demote
  守卫在跑、相机进程 RR/FIFO 线程=0；VI 错误=0；front 雷达 10.008Hz/std 1ms 平滑
  （整机调度健康）——旧三故障模式（10Hz 配置/RT90 饿死/VI 风暴）全部不在。
- 劣化过程：13:06→13:14 fps 60.6→57.8~61.4，63B 1→102→162，xor_fail 0→61，
  implausible→23，`gps_host_offset` +12→+103ms 漂移。签名与 11-16 完全同型。
- **NMEA 口 tm30 实车照杀**：chrony GPS/NMEA 双源 Reach=0，gpsd DEVICES 有
  ttyTHS4 但无 TPV 流。闩死，待断电。
- **停相机不恢复（与台架相反）**：13:14:23 停相机节点+守卫（确认未复活），3 分钟后
  仍 61fps、63B 继续累积——台架 11-16 是"维持性扰动、停相机 33s 恢复"，实车本次是
  **闩死形态**。随后驱动重开端口（termios 重编程）仍 61.1~61.4fps 不恢复。
- **raw 字节层定案**（修复后的 ins_raw_capture.sh，30s 独占抓取）：总字节
  265,059B=8,835B/s ≈满带宽，帧头 BD DB 0B 仅 61.1/s，0 字节桶 8/300——**设备端
  100Hz 满速发帧，链路把 ~40% 流变成乱码**；与 11-16 raw 数字（262,784B/61.1 头/s）
  几乎逐字相同。
- **结论**：实车 tm30 下相机 init 的触发域瞬态可把 WK2124↔INS 二进制链路**闩死**进
  乱码模式（芯片内部态或 CPLD/PWM 域遗留硬件态，termios 重编程不可解），软件手段
  （停相机/驱动重开）均无效；**整机断电是唯一已知恢复手段**，同时恢复 NMEA 口。
  台架"停相机 33s 恢复"结论不可外推到实车。工单①（TZTEK）②（导远）证据升级：
  附本条时间线。
- **处置建议**：断电重启后按 `sensors_all`（无相机）起栈验证 100Hz + chrony 双源
  恢复；确需相机+INS 同开的场景改用 `hb_j5dev_freerun.json` 变体（台架实证 IMU
  干净，**实车未验**，起后必盯 link: 行）。
- 工具坑修复：`ins_raw_capture.sh` 末行 f-string 含反斜杠，py3.10 整脚本编译失败
  （**抓取从未执行**、静默无输出）——11-16 之后该工具实际不可用，本次首用即踩；
  已改为预计算变量版。恢复驱动命令中的 params 文件路径是旧会话残留，实际使用时须
  换当次 launch 的 `/tmp/launch_params_*`。

**2026-12-07 恢复确认（13:27）：**

- 用户处置：~13:19-21 先断传感器域电（Jetson 侧旧驱动进程未死，亲历链路乱码灌入
  28fps→48→81→100fps 转稳，`/tmp/eqm5_ins.log` 末写 13:21:37）；13:23:18 整机重启；
  13:24 `sensors_all`（无相机）重挂。
- 恢复确认：新节点首窗即 99.7fps / **63B=0** / gps_host_offset +12.0ms（上午健康
  基线），4 分钟 63B=0、xor=1；活体 `ros2 topic hz` 100.006Hz / std 1.1ms；
  chrony Stratum1、GPS 源回选 `#*`、Leap Normal——授时链同步恢复。
- **修正**：解除闩死 = **传感器供电域（WK2124+INS）断电循环即可，Jetson 本体无需
  重启**（13:21 链路已恢复而 Jetson 13:23 才重启）；上文"整机断电是唯一恢复手段"
  据此收窄。NMEA 口是否也随传感器域断电恢复（而非整机重启）未单独分辨——两者
  同时发生，按最保守口径仍记"断电循环恢复"。
- 日志去向注记：`sensors_all` 形态下 INS 节点日志在
  `/root/.ros/log/ins570d_node_*.log`，不再写 `/tmp/eqm5_ins.log`（该文件为旧
  tee 残留，13:21:37 后停更）——后续探查勿再引用旧文件。

**2026-12-07 下午定因批（ZCode 主导受控实验，实车）：**

- **R1 freerun 相机 90s**：INS 91~100fps 间歇掉帧（MINFPS=78.9）、63B 0→11 缓增，
  但 **chrony 双源全程健康**；停相机后错误计数立即冻结（维持性，非闩锁）。
- **R2' 硬件触发相机（用户正常 eqm5_all 启动，监视器全程抓拍）**：14:01:53 栈+INS
  →14:03:38 相机（**INS 已提前 105s**）→14:03:50 间歇掉帧→14:08:25 加速塌陷
  74→43→63fps、63B 19→72、xor 25→107——**完整复现 60Hz**。**启动顺序假说被本实验
  否定**（INS 先起 105s 照样 4 分多钟塌陷），"先起 INS 再挂相机"不是修复。
- **NMEA 之死机理钉死**：GPRMC=CPLD 在 ttyTHS4 的输出（GAECX1 手册 p52 确认波特率
  9600/115200 寄存器可配）；硬件触发模式下 SDK 经 ttyTHS1 对 CPLD 发
  SetInitTime+触发配置（libgeaccam 反汇编 `Uart_open` 按 board id 选口，本机 510jx→
  ttyTHS1 正确），gpsd 最后 TPV 精确停在 SDK hb_vin/hb_pwm 事务同一秒（13:39:02）；
  freerun 不做该事务则 NMEA 存活。**杀 NMEA 的是"触发配置/SetInitTime"这条 CPLD 写**。
- **INS 损伤的宿主侧定位（A/B/A/B 冻结实验，40s×5 段）**：相机进程运行=掉帧秒 5/1/
  4+错误缓增；**进程 SIGSTOP 冻结（MIPI 链路继续传图）=掉帧 0、最小 100fps、错误
  零增长**（两轮复验）；解冻立即复发。12 核全忙纯 CPU 负载 40s=完全干净。
  → **INS 损伤 = 相机进程特有的主机侧活动**（VI 采集 DMA+NVJPG 编码带宽等），
  与 MIPI/GMSL 电磁、CPLD 触发、CPU 调度量均无关。
- **闩死态原始字节解剖**（13:18 独占抓取 30s=265,059B）：滑移窗内**每个真实字节后
  插入 0x00**（等价 2 倍步长+相位，偶有相位翻转），另有**陈旧重复段**（帧中部重放
  前帧内容）与**跳段**（帧中部出现下一帧帧头）——SPI 事务级读错（FIFO 计数/指针
  失步），非波特率失配、非设备侧错、非随机噪声。步进式 stride∈{1,2}×相位∈{0,1}
  解码器（bench/ins_slip_decoder.py）可从 61.1fps 救回 76.4fps（+459 帧/30s），
  但救不全——解码侧只能当兜底，治本要 SPI 侧不出错。
- **闭源 wk2xxx_spi.ko 无参数旋钮**（modinfo 无 parm）；irq286 亲和 0-11（未隔离）。
  疑点指向相机 DMA/编码造成的内存带宽/时钟波动（EMC/GPU 脉冲）打坏 wk2xxx SPI 读，
  待验证：`sudo jetson_clocks` 钉死时钟后复挂相机对比（nvpmodel 已是 0/MAXN）。
- **处置小结**：①硬件触发+NMEA 二选一（授时链优先则触发模式不可用，等厂家）；
  ②freerun 可共存但有间歇软劣化（10 分钟内未演化闩死，长时间未验）；③闩死态
  解除=传感器域断电循环；④"60Hz=设备一直发 100 帧、40% 帧被 SPI 读坏"为终版机理。

**2026-12-07 修复试验批（负结果也是结论）：**

- **jetson_clocks 钉时钟无效**：用户 sudo 执行后实测 EMC 钉 3.199GHz 满频
  （nvpmodel_clk_cap/emc）、GPU 1300.5MHz min=max、CPU 全核 2201MHz；复挂相机
  （fps_cap=30）14:30:28 即塌陷 60.4fps——**频率波动理论出局**，故障与动态调频无关。
- **恶化速度 ∝ 相机负载**：fps_cap=10（编码 1×）塌陷用时 4.8 分钟（14:03 批），
  fps_cap=30（编码 3×）塌陷用时 2.5 分钟（14:27 批）——带宽/功耗依赖性成立；
  但 10fps 也塌，减负载只能减缓不能根治。
- **fps_cap 缺省已按用户指令改 30**（eqm5_all/eqm5_all_rgb8/camera.launch.py 三处，
  symlink-install 即生效，12-07 未提交）。
  〔2026-12-10 同步核验注：该改动未落本仓源码——远端工作区与本地三处缺省均为 10，
  疑随后续还原扫除或仅 install 空间生效过；如需 30Hz 发布另行落码〕
- **软件旋钮耗尽**：CPU 负载（12 核忙循环无影响）、时钟（钉死无效）、启动顺序
  （INS 先起 105s 无效）、CPLD 触发（freerun 仍软劣化）均排除；wk2xxx_spi.ko 闭源
  无模块参数。剩余：①**根治=INS 迁 Jetson 原生 ttyTHS UART**（本票 11-16 已立的
  长期方案：带 DMA、脱离 WK2124/SPI 与相机共存的电气路径，需查线束+断电窗口）；
  ②TZTEK 工单（wk2xxx 驱动 + 相机 SDK 主机活动干扰 SPI 读，材料=本票今日全部）；
  ③运营策略：需 INS 高质量的采集/验收场景不挂相机；④解码兜底 stride 解码器
  （61→76fps，救不全，bench/ins_slip_decoder.py 留档）。

**2026-12-07 修复方案批（cpld_filter 垫片，15:29 实车验证）：**

- **用户判别实验闭环凶手**：①cpld-test 手动写触发配置/使能（C8，type 4）→
  **NMEA 存活**（15:07）→ 触发配置写无罪；②SDK 触发 init 杀 NMEA 后用工具回切
  时源（type 3，115200 与 9600 各一次，寄存器全 ACK，其中 0x20030←1/0x20004←1）
  → **GPRMC 仍不恢复**（ttyTHS4 静默）→ 闩锁无法事后解除，只能预防。撞车教训：
  相机节点持 ttyTHS1 期间跑 cpld-test 会互吃应答（第一次 type3 失败即此因），
  须先冻结相机进程再跑工具。
- **垫片抓包定案真协议**：SDK 实际线协议 = `"$tz$"`(0x24 74 7a 24) 寄存器协议，
  非 vendored cpld_protocol_v1.h 的 TCpldV1 结构（头注已勘误）。23B 写帧 =
  magic+0000+0000+cmd0008+族2B+寄存器2B+值2B。**族 0x0002 = 授时源寄存器**
  （0x00020050/54/08/30/04/2c）：SDK 触发 init 全写 0（健康值应为 20004←1、
  20030←1，cpld-test type3 实证）→ CPLD 时域被覆盖 → GPRMC/PPS 闩死；
  **freerun 完全不写该族 → 授时链存活**（35 行抓包对照，族 0x0003 触发配置两模式
  均写）。此族同时是 INS 劣化的放大器嫌疑。
- **修复 = LD_PRELOAD 垫片（终版：值改写，非拦截）** `src/eqm5_camera/cpld_filter/`
  （cpld_filter.c + 自检 4/4 + CMake 随包安装）：对 `$tz$` 帧族 0x0002 中的
  0x00020004/0x00020030 两帧，值字节 [15] 原地改写 0x00→0x01（cpld-test type3
  健康值）后**转发**；其余（族 0x0003 触发配置、cmd 0004 读戳）原样放行。
  camera.launch.py 缺省 `cpld_filter:=true` 注入。
  【15:29 教训，初版"整帧改道"被实测否定】拦截首帧(0x20050)后 SDK 的 ACK 读超时
  → **SDK 中止整个授时/触发使能序列**（后续 5 笔族-2 写不再发出）→ CPLD 触发输出
  未使能 → 触发驱动通道（03~07）无脉冲 → VI 超时复位风暴（1663 条/16min）→ 仅剩
  01/02 两路出流。即该族寄存器**同时承载触发使能与授时域**，只能改值、不能拦帧。
- **15:54 实车终验（值改写版，无断电续验）**：重启相机节点（NMEA 存活态直上）——
  垫片日志 `PATCH reg=0x00020030 值 0000→0001`、`PATCH reg=0x00020004 值 0000→0001`
  实锤改写转发；CPLD 对 20004 回 **errcode=8**（SDK 报 setInitTime failed 但继续）；
  **7 路相机全部 10.0Hz 出流**（采集 CPLD 触发 30fps）、**chrony GPS/NMEA 双源
  Reach=252**（真实惯导时间）、INS 95~99fps / 63B 累积降至 ~1.3/分钟缓滴级、
  gps_host_offset +12.4ms 健康基线、无塌陷。errcode=8 语义进工单询问项。
- 垫片工程注记：SDK 线协议为 `$tz$` 寄存器协议（vendored cpld_protocol_v1.h 的
  TCpldV1 结构与线协议不符，头注已勘误）；垫片哨兵信号 = 日志出现 `PASS` 且族字节
  `00 02`（规则失效）或 PATCH 后 NMEA 仍闩死（值语义变化）；回滚 = `cpld_filter:=false`。

**2026-12-07 冷启动终验与结论修正（16:04）：**

- 断电→缺省触发模式起栈：垫片在全新 boot 自动生效（07:57:32 两笔 PATCH 齐），
  **授时链全程锁住**（chrony GPS `#*` Reach=252 贯穿 INS 塌陷期，GPRMC 为真实惯导
  时间/定位）——「7 路触发相机 + 授时链常驻」共存正式成立。
- 但 **INS 仍在相机 init 后 ~5 分钟塌到 60Hz**（7 路满载：15:58:44 起渐进掉帧、
  16:02:39 起稳定 48~61fps、63B 0→56）。此前"垫片使 INS 无塌陷"的判读取样于
  15:29 运行中 5 路已坏的低负载窗口，**予以修正：INS 的 SPI 劣化是纯负载驱动**
  （7×30fps 采集+编码 DMA），与 CPLD 时域无关——垫片只救授时链。
- 当前栈功能态 = 7 路相机(触发同步) + 授时链活 + INS 60Hz(毒帧门后干净帧)。
  INS 100Hz 的剩余路径 = 票 02（迁原生 ttyTHS0）/TZTEK 工单(wk2xxx 驱动 +
  errcode=8 语义 + freerun 模式表)/导远问询(INS 输出频率可否降 50Hz 减压)。
- freerun 补充实证：`hb_j5dev_freerun.json` 的 port fps=10 字段**不约束自由运行
  速率**（传感器原生 30fps 出流）；`hb_j5dev_freerun30.json`（fps=30）反而选到
  不出流的模式表 → VI 复位风暴（861 条）——freerun 模式表缺口进工单。
  camera_06/07 为触发依赖型传感器（手册明示），freerun 下不出流——freerun 形态
  对 7 路硬需求不可用。

**2026-12-07 用户指令还原**：cpld_filter 垫片及其 launch/CMake 接线、自由跑 30fps 配置
(camera_config_path 透传 + hb_j5dev_freerun30.json) 已全部从源码与 install 空间移除
(未入库, 备份在 /home/nvidia/bench/insdiag/reverted-cpld_filter/)。理由: 垫片只保住授时链,
不解决 INS 掉帧, 且其副作用(二刷 CPLD 寄存器值)未排除为相机 05/06/07 白屏的嫌疑。
本文上文的"值改写垫片"方案随之作废, 现网回到无垫片形态; INS 劣化定因仍未闭环。

**2026-12-07 19:20 定因闭环(内核探针实车, 相机 30fps 满载)**: 上文"WK2124 SPI 读路径被相机
DMA 拖坏/SPI 事务级读错"的说法**作废**, 实测链条如下。
1. 驱动形态(反汇编 wk2xxx_spi.ko): GPIO 边沿硬中断只唤醒内核线程 wk2xxx(SCHED_FIFO 50),
   线程经 spi_sync 逐笔读寄存器/FIFO, 一次取数约 11 笔事务。
2. 直接现象(uart_insert_char 探针): 掉帧字节带 TTY_OVERRUN 标志(WK2124 LSR bit7),
   溢出块前必有 32~46ms 无取数空档; FIFO 256B @115200 仅 22ms 余量。
3. 空档成因(函数探针): 单笔 spi_sync 中位 266us/p99 3.5ms/最大 71ms; 67% 的事务先走
   __pm_runtime_resume(控制器 autosuspend 后逐笔唤醒, 其中 553 次/s 经 tegra_bpmp_transfer
   向 BPMP 请求时钟, 中位 143us)。>10ms 的慢事务 5s 内 50 笔, **全部**卡在 __pm_runtime_resume,
   耗时 30~33ms 或 61~63ms, 每秒一簇(8~9 笔)。真正的传输 tegra_spi_transfer_one_message
   中位仅 43us; irq180 硬中断处理 2us 且 CPU 及时 => 与 CPU 被占/中断延迟无关。
4. 修复: `echo on > /sys/devices/platform/bus@0/c260000.spi/power/control`(禁止该控制器
   runtime suspend)。同机同相机 30fps: INS link 59.0 -> 100.0 fps(20s 内), 持续 ≥5min 99.6~100.2,
   IMU 话题 98.9Hz; spi_sync 中位 42us/p99 209us/最大 0.83ms, BPMP 请求 0 次。
   已固化为 systemd 单元 eqm5-spi-awake.service(enabled, 开机自动; ExecStop 回 auto)。
   探针/分析脚本: /home/nvidia/bench/insdiag/ (trace10.sh + ana12.py 可复测)。
5. 未闭环: 相机运行时为何 runtime resume 成簇卡 31/62ms(每秒周期)的上游来源未追;
   冷开机未实测(单元已 enable); 长时(>10min)未实测。相机 05/06/07 白屏为独立问题未定位。
