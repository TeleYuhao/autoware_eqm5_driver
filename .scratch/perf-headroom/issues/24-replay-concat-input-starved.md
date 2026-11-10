# 24: 回放 concat 5.4~8Hz 非算力瓶颈——bag 源帧率缺损输入饥饿, 实车已达 10.16Hz

- created: 2026-11-10
- status: 实验闭合(离线包分析 + 全栈计量台架 + tegrastats 三源证据)
- labels: ready-for-human

## 问题

"全栈回放 concat 只有 6.9~8.0Hz(票据 17 基线 7.18Hz), 目标 10Hz, 瓶颈在哪?"
(外部建议按"先 tegrastats + 分段耗时, 勿急改 DDS"路线执行)

## 证据链(2026-11-10 晚, 三源交叉)

### ① bag 离线源速率(timesync_report.py, eqm5_20261104_160154, 594.3s)

| 源 | 帧数 | 速率 |
|---|---|---|
| lidar/front | 5467 | 9.20Hz |
| lidar/rear | 5435 | 9.15Hz |
| lidar/right | 4474 | **7.53Hz** |
| lidar/left | 3225 | **5.43Hz** ← 最慢源 |
| camera×7 | 3431~3912 | **5.8~6.6Hz**(相机也不是 10Hz 录的) |
| IMU | 40272 | 67.8Hz |

包录制于 2026-11-04(票 08 诊断的 rcvbuf=1MB 丢包时代, 雷达 socket 突发溢出
front 28.9万/rear 15.8万 包)——**录包时源就在丢帧**。

### ② 全栈计量台架(meter_budget_20261110_193623, 裁剪全栈+localization on,
bag 240s@1.0x, 调优 DDS, Loaded=25 异常=0)

计算侧全员富余(10Hz 预算 = 100ms/帧):

| 节点 | processing p50/p95/max | cyclic p50 | 判定 |
|---|---|---|---|
| cuda_preproc ×4 | 1.2~2.9 / ≤4.3 / ≤12.4 ms | — | 计算充裕 |
| **concat** | 5.7 / 33.7 / **101.8 ms** | **139.5ms** (p95 433/max 563) | **等待主导** |
| cuda_scan_ground_filter | 2.5 / 4.4 / 20 ms | 151.6ms | 等待(跟随 concat) |
| clustering | 21.8 / 31.2 / 49.9 ms | 152.6ms | 等待(跟随 concat) |
| compare_map_filter | 1.1 / 1.5 / 4.8 ms | 152.1ms | 等待 |
| map_based_prediction | 0.1 / 0.1 / 0.7 ms | 110ms | 跟随 |

- 输出实测: concat **5.81Hz**, ground seg **5.81Hz**(1:1 跟随), tracking 9.32Hz
- 全链 cyclic_time 锁步在 139~152ms = 整条链跟着 concat 的鼓点走; p95
  433~452ms 长尾 = 等 left 雷达下一帧(其周期 184ms > 窗口 0.15s)
- 算术: 四源对齐 + 窗口 0.15s 语义下, 输出上限被最慢源钳制在
  **5.43~7.2Hz 带**, 实测 5.81 恰落在带内; 历史 6.92~8.0Hz = 同机理的
  窗口/测量方差, "7.18Hz"是该分布典型值, **不是算力上限**

### ③ 硬件负载(tegrastats, 两轮台架一致)

- CPU avg 30~44%(12 核), 容器 cgroup 4.2 核 avg / 8.5 核 peak
- GR3D avg 6.4% / p95 24~26% / max 98%(推理脉冲), RAM 峰值 16.1GB/62GB
- EMC 字段本机 tegrastats 不输出(TZTEK 内核), CPU/GR3D 已足以下结论
- **没有任何资源饱和**

### ④ 实车反证(已在册)

- 2026-11-09 实车真实四雷达流: concat 跟满 **10.00Hz**(票 17 实车 A/B)
- 2026-11-10 组合场景补 rsp/TF 后: **10.16Hz 稳定**(bringup-combo/票 02)

## 结论

回放台架 concat <10Hz = **bag 源帧率缺损(录包时代驱动丢包)的输入饥饿**,
不是栈性能问题。链上所有节点 processing_time 距 10Hz 预算有一个数量级
富余, 硬件三项负载全部宽松。对回放 concat 做栈侧优化是伪命题。

## 建议

1. 需要回放形态拿到 10Hz 代表性基线 → 用现驱动(rcvbuf 8MB + 授时收敛)
   **重录一包**(四源应满 10Hz), 旧包仅作功能回归用
2. 实车性能以票 02 的 10.16Hz 为基准; 剩余实车项 = 票 08 清单(内存爬升
   7GB 复测 / 观测端至多一个 / 融合链翻 true 验证窗口)
3. 实车授时后 concat 窗口收紧 0.15/0.45 → 0.05/0.2(在册, 票 19 口径)

## 附: 台架纪律新增

并行会话互踩实证(2026-11-10 19:23/19:24 两次: 双方清场 pkill 对杀对方
stack/bag, 产物全废): **台架脚本启动前应做并行守卫**(pgrep
meter_/bench_ 脚本在跑即中止)。bench_bottleneck_110.sh v2 已内置该守卫;
meter_budget.sh 尚无, 建议补齐。

## 产物

- 计量台架: sensor_logs/meter_budget_20261110_193623/(预算表+tegrastats)
- 首轮互踩作废轮: sensor_logs/bench_bottleneck_20261110_192000/
- bag 源速率: timesync_report.py 输出(本票表①)
- 解析器: /home/nvidia/parse_bench_110.py; 台架脚本: /home/nvidia/bench_bottleneck_110.sh(v2 含并行守卫)
