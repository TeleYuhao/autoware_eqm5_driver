# 票 23: Autoware 官方文档对齐性能审计——ipfrag/sysctl + 整树 -O0 修复

- created: 2026-11-10
- status: 主体完成（2 项运行时修复已落地），2 项待办（用户 sudo 持久化 / 台架 A/B）
- labels: ready-for-human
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

- [ ] **A（用户 sudo，一次性）** sysctl 持久化，重启不回退：
  文件已备好 `/tmp/10-cyclone-max.conf`，执行
  `sudo cp /tmp/10-cyclone-max.conf /etc/sysctl.d/ && sudo sysctl --system`
  内容 = 文档原版（rmem_max 2GiB 一并按文档落，覆盖 sysctl.conf:71 的 40MB 也无碍）+ ipfrag 两项
- [ ] **B（下次台架 A/B 顺带）** 生产 cyclonedds.xml 补
  `<Internal><SocketReceiveBufferSize min="10MB"/></Internal>`
  （文档模板项；当前靠 rmem_default=40MB 兜底属隐式依赖，显式化后
  bench_fullstack_053 回归一次）——与票 22 优化批任意一轮台架并验即可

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
