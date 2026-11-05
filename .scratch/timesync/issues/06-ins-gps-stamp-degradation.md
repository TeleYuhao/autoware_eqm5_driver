# 06: INS GPS 授时批量回退（2026-11-04 实测 90% 帧回退主机时间）

**Status:** needs-info（待上车复测 + 抓包定位）

**问题（2026-11-05 日志分析发现）：** 11-04 下午五个会话中，两个有 INS
数据的会话链路统计异常，与历史基线严重偏离：

| 会话 | fps | xor_fail | gps_stamp_fallback | gps_host_offset | bad_fix_drop | 63B 帧 |
|---|---|---|---|---|---|---|
| 11-04 14:56 | 100.0 | 68 | **92%** | — | 6 | — |
| 11-04 15:28 | 100.1 | **860** | **90%** (228340/253456) | **+90ms** | 71 | **513** |
| 10 月下旬（宿主机日志基线） | 100 | **0** | **0%** | +27ms | 无此字段 | 0 |

**解读：**
- GPS 时间可用性崩塌（fallback≈90% = `gps_time_valid()` 大面积失败或戳被
  L3 守卫拒收）→ 时间戳退化为主机时间，串口批读抖动直接进 stamp——
  与 concat 丢批（perf-headroom 05）互相放大
- offset +90ms（基线 +27ms）与 xor_fail 860、混入 513 帧 63B 帧
  （另一波特率档帧型）共同指向**串口链路质量劣化**（EMC/连接器），
  与 ins-poison-frames 01 的"间歇性、环境相关"结论一致但量级更重
- `sync_steps=2`：授时门步进过主机钟 2 次（毒帧三层门已防带飞，步进
  属正常工作）
- bad_fix_drop=71：本地经纬度守卫在持续拦截（守卫本身工作正常）
- 15:11 会话 INS 0.0 fps：串口整段无数据（配置或接线问题，待回查当时场景）

**Scope：**
- [ ] 上车复测：起 INS 看 `gps_stamp_fallback` 增长率与基线对比
- [ ] `tools/capture_verify.py` 抓 5 分钟包 → `tools/analyze_values.py`
      数值级分析（week/tow 分布、异常帧率），与 10-13 干净包对比
- [ ] 物理排查同 ins-poison-frames 01 清单（线缆/接地/EMC 间距/示波器）
- [ ] 定位后决定：驱动侧再加门（如 GPS 可用率滑动窗降级）还是硬件整改

**Blocked by:** 上车复测 + 抓包定位 实车；与 ins-poison-frames 01 的车上排查项并案执行

## Comments

**2026-11-05 创建：** 证据来自 11-04 五会话横向对比（容器
/root/.ros/log，ins570d_node 链路统计行）。影响面：授时链（INS_SYNC_HOST_CLOCK
编排依赖 GPS 时间质量）+ 全传感器时间戳对齐 + concat 时戳匹配窗口。

**2026-11-05 补充（GEACX1 手册 V1.3 解读，根治候选）：** 域控 CPLD
（Spartan6 LX16@100MHz）自带完整授时/触发链——①授时源三选一：CPU /
内部 GPS / **外部惯导 RS232 GPRMC + TTL PPS**（切换脚本官方现成：
`510g_r3_0_external_time_service*.py`，D1=GPRMC、J2=PPS）；②PPS 保持
机制完备（源丢失保持输出、恢复即对齐、±2us）；③CPLD 记录**每个相机
触发上升沿的硬件时间戳**（10ns 级精度、小数 8 位、CPU 串口可读回）。
⇒ 根治候选拓扑：`INS570D → CPLD 授时 → CPLD 同时打相机触发时间戳 +
给 CPU 授时（PPS/GPRMC→chrony）`——全系统统一到惯导时基，绕开 GPS
可用性问题；相机时戳从 SDK 软件打戳升级为硬件溯源（CAMERA_STAMP_OFFSET
补偿的存在即为软件时戳抖动的证据）。上车时顺带核实：SDK 是否已消费
CPLD 触发时间戳（`cpld-test` 输出证明时间戳链路是通的）。
