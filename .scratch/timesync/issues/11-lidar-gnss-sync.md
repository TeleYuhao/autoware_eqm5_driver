# 11: Vanjee 雷达外部授时——PTP 主线（官方手册实锤）

**What to build:** 为 4×Vanjee（760A 前/后、750E 左/右）落地 PTP 外部授时并验证包时间戳质量。

**官方手册实锤（2026-11-06 用户提供 WLR-760A_V3.1 / WLR-750E V0.0.3）：**
- **PPS+NMEA 分支正式关闭**：760A 引脚表无授时引脚（VCC/预留×3/GND/K15/Ethernet_N/P），750E 引脚表（VCC/NC×4/GND/NC×2/Ethernet_N/P）同样没有——硬件不存在该接口，PTP 是唯一外部授时路径；
- **包内自带时钟源字段**：760A `1 内部/2 NTP/3 PTP/4 gPTP/5 GPS`，750E `1 内部/2 NTP/3 PTP/4 GPS`（默认 0x03=PTP）——**同步状态可直接从数据流验证**；
- **包内时间戳**：Unix epoch（1970-01-01）秒+纳秒分离，语义 = **当前周期内第一个点的测距数据产生时间**；750E 明确"时间戳由雷达根据 PTP 协议同步时间后给出"；
- 750E 状态包（每秒自发）含**时间同步状态**字段（字节 72：0 未同步/1 NTP 已同步）——PTP 锁定后的枚举值待台架实测；
- 760A 车载以太网 1000Base-T1（媒体转换器注意）；**车上现行 IP 已规划好（2026-11-06 核对 config yaml，手册默认 IP 仅出厂态）**：760 前=.20/:2001、760 后=.30/:3001、750 左=.40/:4001、750 右=.50/:5001，主机 eno1=192.168.10.88——无冲突，无需改址；换新雷达时按此表用上位机工具改址；

**台架验证清单（不依赖厂家，可先行）：**
1. 装 linuxptp，`ptp4l -i eno1 -H -m --step_threshold=1` + `phc2sys`（eno1 PHC/onestep-sync 已实测支持）；
2. 雷达作 PTP slave 接入（现行 IP 即可），读包内时钟源字段（期望 760A=3 或 4、750E=3）与 750E 状态包时间同步状态字段；
3. 时间戳质量：包时间戳 vs 主机钟 δ（`timesync_check.py` 口径）、锁定时长、失锁漂移（手册仅定义概念未给数值，实测回填）；
4. nebula 驱动与 760A V3.1 协议版本兼容性核对（FF CC 帧头/圈号/总包数等字段布局）；

**验证通过后：** 跑 `lidar_clock_verdict.py` 完成 D1 判定（票 02），决定 4 份 yaml 的 `use_sensor_time` 切换（点云戳从收包时刻升级为包内真实采集时刻）。

**Blocked by:** None（台架验证可先行；750E 固件更新需 WanJiLaserTestTool）

**Status:** ready-for-human

- [x] linuxptp 装机，ptp4l 在 eno1 起 grandmaster —— 2026-12-01 已固化（autoware_eqm5 仓票 06）：eno1 GM（UDPv4/E2E）systemd 常驻 + eqm5-ptp-gate 门控；边界：门控仅 (re)start 时判定一次，运行期上游失锁不停播（归票 08）
- [x] 雷达（现行 IP .20/.30/.40/.50）接入 PTP，确认从时钟锁定 —— 2026-12-01 首验 + 12-02 复测：left/right/rear 三台 LOCKED；**front（.20）未上电、无自身锁定证据**
- [x] 包内时钟源字段实测（760A/750E 锁定后各自读数） —— 2026-12-02 现场：三台（750-left/750-right/760-rear）clock_source=3 占比均 100%；front 未测（未上电）
- [ ] 750E 状态包时间同步状态字段 PTP 枚举值实测 —— **仍缺**：12-02 采集窗口未收到 750E 状态包，byte72 的 PTP 枚举值至今无实测
- [ ] 时间戳 δ/锁定时长/失锁漂移实测回填 —— 部分完成（2026-12-02）：δ 已回填——750E 整秒偏移定版 37.00s（runs/20261202-lidar-offset-remeasure/，−36.96 作废系包龄污染）；现场验证 1（left/right 配 -37.0、rear 尚配 0）：三台 PTP LOCKED，left/right 帧龄 ~119ms 时戳同相，rear 快 36.9s 判不通过、已定位为设备侧 utc_offset 已改 0；现场验证 2（三台均 -37.0）：left −2.33 / rear −1.53ppm 在门内、**right −10.65ppm 超出 60s 窗 |斜率|≤10ppm 门（判 NOT-LOCKED，建议 180s 正式判据窗复测）**，三台 clock_source=3 占比 100%、戳与主机钟差 0（换算生效）、帧龄中位数 left 119 / rear 100 / right 119ms。锁定时长：12-01 与 12-02 复测两轮 LOCKED。**失锁漂移未做**（失锁注入试验需 sudo 停 ptp4l@eno1，未执行）
- [ ] nebula 驱动协议兼容核对 —— 现役驱动已多日稳定解析 760A/750E 并出图（间接兼容证据）；逐字段正式核对记录未见，留待
- [ ] `use_sensor_time` 切换决策（联动票 02 D1） —— 2026-12-02：代码能力已落地（票 07 步 2：`decoder.timestamp_offset_sec` 默认 0.0、clock_source 失锁节流告警），现场验证 left/right/rear 以 -37.0 配置换算生效（param get 三台均 True/-37.0、戳与主机钟差 0）；**生产默认翻转待用户拍板（票 07 待决 1）**，front 欠证据待补测且翻转前须先只读核对其 utc_offset

## Comments

**2026-12-02 翻转与帧相位注记（票 07 步 4）：** ①**三台已翻转**——用户当日明确授权（「翻转三台没问题」），left/right/rear 三份 yaml 已切 `use_sensor_time: true` + `timestamp_offset_sec: -37.0`，front 保持 false（疑似故障、未上电、无自身证据；恢复后先只读核对其设备侧 utc_offset，POST http://192.168.10.20/customer/devparam?op=query，再单独翻转）。依据 = 三台统一 −37.0 的复测（2026-12-02 12:14–12:18 CST）：帧龄中位数 left 119.5 / rear 100.2 / right 118.6 ms，全部为正且稳定，PTP 占比 100%。回滚 = 三份 yaml 改回 false 并删 offset 行，重启驱动即生效（symlink-install）。上方清单「生产默认翻转待用户拍板」一行自此被本条取代（历史正文不改）。②**时间尺度合理性门已落地**——两版 wrapper 在 use_sensor_time=true 时比对换算后帧时戳与主机钟，相差超 5 秒即 5s 节流 ERROR（常量 `VANJEE_STAMP_SCALE_GATE_NS`，grep "time scale gate" 排障；只报不纠正、不回退、不丢帧）。③**帧网格相位实测**——两台 750E 帧时戳完全同相（偏移 0.000ms、帧周期 100.000ms）；rear 760A 帧周期 99.950ms（10.005Hz），帧起始相位相对 750E 在 ±50ms 内匀速扫动（60s 内从 −47ms 扫到 +47ms）。PTP 锁的是钟不是扫描相位，这不是时戳错误，但 rear 与 750E 同周期帧的时戳差会周期性达到 ±50ms：票 01「源间离散度 p50<20ms」对 rear 因此天然不成立，它约束的是 concat 窗口下限（理论下限约 0.10）而非时基正确性；concat 收窗（收到 0.05）计划作废，noise_window 保持 0.15（autoware_eqm5 仓票 07 Comments「帧网格相位」条）。

**2026-12-02 现场验证注记（票 07 步 3）：** 设备侧新发现——760A web 配置（POST `/customer/devparam?op=query`，只读）有「UTC偏移值」`utc_offset`：为 37 时设备自换算输出 UTC、为 0 时与 750E 一样输出 TAI；rear（.30）已于 12-02 上午核对并置 0（time_switch=0 PTP、ptp_switch=0 开启、ptpstatus=1）。**驱动侧换算规则：报 TAI 的雷达（750E 恒如此；utc_offset=0 的 760A）取 `timestamp_offset_sec: -37.0`；utc_offset=37 的 760A 取 0。** 分析工具口径（12-02 加固①落地后改写，本注早前「对 760A 按『戳=UTC（H=0）』旧模型判读、rear 须按 H=37 人工校正」的说法作废勿照做）：`analyze_lidar_probe.py` 现对每台同时检验 H=0.00 与 H=37.00 两个假设并输出「时间尺度： UTC / TAI(+37s) / 异常」，不按机型预设——rear（utc_offset=0）无需人工校正，直接采信工具逐台判定输出（ptp_gm README 旧口径段已同步改写）；12-02 现场 60s 窗 750-right 包钟斜率 −10.65ppm 超出 |斜率|≤10ppm 门（同窗 left −2.33 / rear −1.53 在门内），建议 180s 正式判据窗复测。离散度工具修补已要求并已落地（12-02 加固③）：被排除的源必须点名并以退出码 4 失败；退出码 4 现只用于时标异常或某源排除占比 >2%，并输出各源圆周相位分布与帧周期（phase 行）（12-02 曾把 rear 静默剔除假通过，现场验证 2 实测退出码 4 生效）。

**2026-11-06 官方手册裁决（用户提供 WLR-760A_V3.1_20250427A / WLR-750E V0.0.3）：** B1（PPS+NMEA）按手册关闭——硬件无引脚；若需穷尽可问 FAE"预留/NC 针脚是否有隐藏授时功能"。B2 大部分自答（包内时钟源字段+时间戳语义），仅剩 PTP profile 细节/失锁漂移数值/750 状态枚举三个小项。750E 售后邮箱 lidar_service@wanji.net.cn / 010-59766766 可直接联系。默认时钟源 750E=0x03(PTP) 暗示出厂即按 PTP 场景设计。760A 时钟源枚举含 5=GPS 但无 GPS 引脚——疑协议预留，问 FAE。
