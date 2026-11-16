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
- [ ] 下次断电补验：30Hz 触发的相机初始化是否仍杀 NMEA 口（+5s 杀手在 tm10/freerun
      两种形态下行为不同——freerun 未验证 NMEA，tm10 已杀；tm30 的 NMEA 影响待断电后测）
- [ ] 残余观察：30Hz 触发下 INS 仍有 ~1% 轻微软化与偶发瞬跌（11 分钟观测一次 79.9Hz），
      实车复验；若不可接受→用 freerun 变体或走工单①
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
