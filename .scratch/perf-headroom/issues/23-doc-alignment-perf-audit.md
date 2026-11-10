# 票 23: Autoware 官方文档对齐性能审计——ipfrag/sysctl + 整树 -O0 修复

- created: 2026-11-10
- 消歧: 本目录另有并行会话同号票 `23-compute-governance-budget-isolation-morphology.md`
  （算力治理），引用票 23 时请带文件名
- status: 完成（sysctl 持久化 ✅ / SocketReceiveBufferSize 挂载+台架验证 ✅ / 剩余移交项见各节）
- labels: wontfix
- 基线: `~/autoware-documentation`（上游最新 8a9f5d1）——
  performance-troubleshooting / dds-settings / perception-tuning 三页

## 审计结论总表

| 检查项 | 文档要求 | 现机实测 | 判定 |
|---|---|---|---|
| 编译优化级别 | Release/RelWithDebInfo | autoware 树 484 包全 Release ✅；**driver/description 两树整树空 = -O0** | ❌ 已修复（本次重编） |
| `net.ipv4.ipfrag_time` | 3 s | 30 s（默认值，未持久化） | ❌ 已修复（运行时） |
| `net.ipv4.ipfrag_high_thresh` | 128 MB | 4 MB（默认值） | ❌ 已修复（运行时） |
| `net.core.rmem_max` | 2 GiB | 40 MB（sysctl.conf:71） | ✅ 不改——驱动 rcvbuf 8MB + DDS 10MB 需求已覆盖，2 GiB 过度 |
| RMW_IMPLEMENTATION | rmw_cyclonedds_cpp | 容器 root bashrc:102 + 宿主 bashrc:10 均 ✅ | ✅ |
| CYCLONEDDS_URI | 指向有效 xml | 双侧指向同一文件（md5 一致） | ✅ |
| ROS_LOCALHOST_ONLY | **不得设置**（rmw_cyclonedds#370） | 双侧均未设 | ✅ |
| lo 多播 | 必须开启 | 标志在位 + multicast-lo.service enabled（oneshot inactive 属正常） | ✅（2026-11-10 已持久化） |
| nvpmodel | —（Jetson 惯例） | MAXN | ✅ |
| cyclonedds.xml 主参数 | lo 绑定/AllowMulticast | FragmentSize 32kB + WhcHigh 8MB（票17 本地调优，优于模板） | ✅ 有意偏离，保留 |
| fusion_common 数组尺寸 | **必须等于相机数** | 6 元素（上游默认）vs `number_of_cameras=3` | ⚠️ 潜伏雷（融合批次修，见下） |
| SocketReceiveBufferSize min=10MB | xml 模板含此项 | 缺（rmem_default=40MB 兜底） | ⚠️ 待办（台架 A/B 后补） |

## 已落地（2026-11-10）

1. **ipfrag 运行时修正**：容器 privileged+net=host 直写共享 netns，
   `ipfrag_time=3 / ipfrag_high_thresh=134217728` 已生效（宿主 sysctl 复核一致）。
   文档警告原文"If you don't tune these settings, Autoware will fail to receive
   large data"——大消息走 eno1（MTU 1500）时 64KB 数据报必 IP 分片，4MB 阈值
   易打满丢片。（lo MTU 65536 不分片，故此前台架未暴露）
2. **driver/description 两树 Release 重编**：容器内
   `colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release`。
   19+9 包此前全 -O0 运行（nebula 4 雷达解码、eqm5_camera 7 路、INS 100Hz
   解析、CAN 100Hz 均无优化）。AGENTS.md 编译节命令已补 flag 并立规矩。
   验证：driver 树 21 包 CMakeCache 全 Release；description 树 8 包全
   Release（excluded 子树死缓存 build/autoware_perception_launch 已清——
   该包 11-06 迁移后被 COLCON_IGNORE，install 里的 symlink-install 残留
   **仍是活的运行时覆盖**：launch 文件符号链接直指 fork 源，改动即生效；
   注意该状态下**新增文件**不会传播，只能改既有文件）。

## 待办

- [x] **A（用户 sudo，一次性）** sysctl 持久化——2026-11-10 20:46 已落地
  `/etc/sysctl.d/10-cyclone-max.conf`，ipfrag 两项运行时+重启态均生效。
  **precedence 备注**：文件里 rmem_max=2GiB 一行实际不生效——
  `/etc/sysctl.d/99-sysctl.conf → /etc/sysctl.conf`（字典序 99- 最后加载），
  sysctl.conf:71 的 40MB 覆盖之。这正合本票审计结论（40MB 覆盖 DDS 10MB
  + 驱动 rcvbuf 8MB 需求，2GiB 属过度），视为有意保留，勿动 sysctl.conf:71。
- [x] **B** 生产 cyclonedds.xml 补 `<SocketReceiveBufferSize min="10MB"/>`
  ——**2026-11-10 已挂载并台架验证通过**（用户选定"现在挂+台架"）
  - **语义实证（容器 0.10.5）**：`min=` 是硬下限——不可满足时
    `rmw_create_node: failed to create domain`，全节点起不来（非降级告警），
    失败日志清晰（`failed to increase socket receive buffer size to at
    least X, current is Y`）。挂上后启动链新增对 rmem_max 的硬依赖，
    失败形态从隐性塌陷换显性断链（利诊断）；新机部署须先落 10-cyclone-max.conf
  - **台架 A/B（bench_fullstack_053，对照 2026-11-07 基线）**：

    | 探针 | 11-07 基线 | 今日（挂后） | 判定 |
    |---|---|---|---|
    | Loaded node | 12 | 22 | 更优（更多节点载入）|
    | 构造异常 | 0 | 0 | 持平 |
    | camera_01 rect | 0.096~0.411s | 0.076~0.423s | 持平 |
    | concat 点云 | 0.006~0.266s | 0.042~0.487s | 持平（大消息跨进程收发正常）|
    | detection/objects | 未发布 | 未发布 | 持平——基线即空，非本次回归 |
    | rois0/1 / yolox | 0 | 0 | 持平——lidar-only 形态本无 2D 检测，探针是票17 融合期判定项 |
    | error 行 | 87154 | 16 | **大幅减少**（基线含 lo 无多播告警时代噪音）|
    | DDS 发现 | "lo is not multicast-capable"×3 | 无 | 改善（11-10 多播修复生效可见）|

  - 16 条 error 全部归因既有良性项：4×vanjee bind 失败（无雷达硬件，
    AGENTS.md 已载）+ 8×TRT 跨设备告警（票22 已知）。零 DDS 相关错误。
    原始证据：`bench23-post-xml-change.log` / `bench053-baseline-1107.log`
    （本票目录）

## 移交票 22 的潜伏雷（不属本票动手范围）

- `fusion_common.param.yaml` 四个数组（rois_timestamp_offsets 等）均为上游
  6 相机默认值，而融合入口 `number_of_cameras=3`（EQM5 3 台前向）——文档
  perception-tuning 明确警告"array sizes must be equal to your camera count"。
  融合链回 `use_camera_lidar_fusion:=true` 前必须：
  ① 数组裁到 3；② offsets 换实测值（`calib_camera_latency.py`，票 03 参考值），
  文档建议未测时先置 0。

## 可选项（记录不实施，热耗权衡属用户决策）

- CPU governor 现为 schedutil：`jetson_clocks`（=performance governor）可硬化
  调度延迟，代价是持续高频热耗——车端长期运行需权衡，票 22 优化批如需
  时延毛刺再评估。

## 合规项存档（免重复审计）

- MaxMessageSize 64000B vs 模板 65500B：均 < lo MTU 65536，无差异，不动
- MaxAutoParticipantIndex=1000 vs 模板 ParticipantIndex=none：Humble 下
  手法等价（Jazzy 才有 32 上限问题），不动
- 融合默认 false（票 18 段错误修复后按"一次出车只验一个变更"节奏回开）
