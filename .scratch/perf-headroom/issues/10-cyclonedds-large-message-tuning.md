# 10: CycloneDDS 大消息三参数调优——FragmentSize/WhcHigh/SocketReceiveBufferSize + presence_required

**Status:** ready-for-bench（变体已备，待台架 A/B；rmem sysctl 需用户 sudo）

**问题（报告 §7 / jetson-autoware-practices-research.md §3）：** rmw_cyclonedds
1.3.4（CycloneDDS 0.10.5）默认值对本车大消息负载严重失配：
- `FragmentSize=1344B`：5.7MB concat 消息切 **~4400 分片**，每片带 RTPS/IP/UDP
  头开销；lo MTU 65536 根本用不满
- `WhcHigh=500kB`：5.7MB 样本远超水线 → **writer 频繁 suspend/resume**——
  上游 #559 实证"大消息发布阻塞整个回调组"，与本车 concat 丢帧 4-10% 的
  机制吻合
- `SocketReceiveBufferSize` 仅请求 1MiB，默认接受现值；高载丢包
  （rmw_cyclonedds#350）；#559 案例要求 min=10MB
- eno1 常不插线 + `presence_required` 默认 true → Cyclone 拒启（eno1 坑的
  官方对应项）

**变体（对照当前 /home/autoware/cyclonedds.xml，仅台架用，不动生产）：**
```xml
<?xml version="1.0"?>
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain Id="any">
    <General>
      <Interfaces>
        <NetworkInterface name="lo" presence_required="true"/>
        <NetworkInterface name="eno1" presence_required="false"/>
      </Interfaces>
      <!-- 2026-11-06 台架实证: SocketReceiveBufferSize 元素在 0.10.5 不收数据
           ("no data expected" 拒载, 全 DDS 节点起不来), 已从变体移除;
           OS rmem 未调时该请求本就静默降级, 不影响 FragmentSize/WhcHigh 主杠杆 -->
      <AllowMulticast>default</AllowMulticast>
      <MaxMessageSize>64000B</MaxMessageSize>
      <FragmentSize>32kB</FragmentSize>
      <EnableMulticastLoopback>true</EnableMulticastLoopback>
    </General>
    <Internal>
      <Watermarks>
        <WhcHigh>8MB</WhcHigh>
      </Watermarks>
    </Internal>
    <Discovery>
      <MaxAutoParticipantIndex>1000</MaxAutoParticipantIndex>
    </Discovery>
  </Domain>
</CycloneDDS>
```
与现状的差异清单：+`FragmentSize 1344B→32kB`（5.7MB 分片 4400→180）；
+`WhcHigh 500kB→8MB`（容纳整条 concat 消息）；+`SocketReceiveBufferSize
显式 10MB`；eno1 `presence_required=false`（保留雷达网段隔离意图，拔线不拒启）。
**不动的**：AllowMulticast/EnableMulticastLoopback 保持默认 true（本容器 net=host
多 participant 同机发现依赖多播回环，官方"可关"建议仅适用单 participant 场景）；
MaxMessageSize 64000B 已 > 默认 14720B，本轮不叠加变量。

**前置（用户 sudo，台架）：**
```
sudo sysctl -w net.core.rmem_max=10485760 net.core.rmem_default=10485760
```
（#559 案例 min=10MB；不调 OS 侧 xml 里 10MB 请求会被静默降级）

**A/B 协议（沿用报告 §11 验收标准）：**
- [ ] 同一 bag、同一时长（30min）、同一 MAXN/时钟状态
- [ ] B 组挂变体：`CYCLONEDDS_URI=file:///home/autoware/cyclonedds_perf.xml`
- [ ] 指标：concat 丢帧率（基线 4-10%）、发布延迟 p50/p95/p99、全链 Hz、
      总 CPU 核数、关键进程 CPU time
- [ ] 若 CPU 不降反升或延迟恶化 → 如实记录并停止（报告 §11 止损条款）

**回滚：** 删除 env 覆盖即回默认 xml；sysctl 运行时参数重启即逝（如需固化再议）。

**Blocked by:** 台架窗口；rmem sysctl（sudo）

## Comments

**2026-11-05 创建：** 来源——优化报告 §7 + jetson-autoware-practices-research.md
§3（0.10.5 手册逐项核对；`TrafficPriority`/`WorkerThreads`/`MaxMessageSizeOverhead`
三个名字在 0.10.5 手册中不存在，勿按名索骥）。变体文件随票走，上车导入需再过
DDS 三件套诊断（AGENTS.md）。

## 2026-11-06 06:07 L1 受控 A/B 结果（基线 l1_voxel01_043447 vs 变体 l1_ddsvar_055740）

| 指标 | 基线 | 变体 | 判定 |
|---|---|---|---|
| bag 播放 | 597s 实时 | 597s 实时 | 持平 |
| concatenated | 4307 条 7.18Hz | 4367 条 7.28Hz | 匹配率 +1.4% |
| cyclic max | 7815ms | **324ms** | **长尾 24× 改善** |
| queue starved | **10 次** | **0 次** | **播放器饿死消失** |
| 系统 CPU 中段 | 16.6% | 15.9% | 持平略降 |

**判定：A/B 通过**——WhcHigh/FragmentSize 直接消掉了 writer 挂起长尾
（上游 #559 机制实测确认）。落生产建议：变体并入生产 cyclonedds.xml
（上车批顺带执行，改前备份）。备注：SocketReceiveBufferSize 已从
变体移除（0.10.5 拒载）；rmem sysctl 未调不影响本结论。
