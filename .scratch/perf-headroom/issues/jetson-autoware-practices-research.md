# Jetson AGX Orin × Autoware 系统级优化实践调查（纯网络取证）

- 调查日期：2026-11-05
- 调查方式：GitHub API / raw 文件 / 官方文档直接抓取（WebSearch 配额受限期间以 GitHub API 与文档直读为主，关键结论均给出可回查链接与版本）
- 对照车机事实：AGX Orin 64GB 12 核、JP6.2/R36.4.7、内核 5.15.148-tegra（LOCKDEP=y，非实时）、Autoware Universe 0.51.0 + core 1.8.0、RMW=cyclonedds、单一 `/pointcloud_container`（传感+感知混装）、传感侧 intra=false、感知侧 intra=true、cyclonedds.xml 绑 lo+eno1、MaxMessageSize=64000B、governor=schedutil、MAXN 已设、jetson_clocks 未开、TL 检测/分类已 fp16
- 版本锚点（关键）：Humble 发行版 CycloneDDS = **0.10.5**（rosdistro `humble/distribution.yaml`：cyclonedds 0.10.5-2，branch releases/0.10.x）；Humble rclcpp 当前 **16.0.23**（2026-11-03，index.ros.org）

---

## 1. Autoware 官方 intra-process 支持

### 1.1 flag 位置与默认值（以 autoware_launch tag `0.51.0` 树逐一 grep 为准，共 101 个 launch 文件）

| 文件（autoware_launch@0.51.0） | 事实 |
|---|---|
| `sensor_kit/sample_sensor_kit_launch/common_sensor_launch/launch/nebula_node_container.launch.py` | `add_launch_arg("use_intra_process", "False")`（L267），经 `extra_arguments=[{"use_intra_process_comms": ...}]` 传给雷达驱动、cropbox、distortion corrector、ring_outlier_filter（L137-221）——**传感侧默认关闭**（与车机现状一致） |
| `tier4_universe_launch/tier4_perception_launch/launch/perception.launch.xml` | 点云预处理节点直接硬编码 `<extra_arg name="use_intra_process_comms" value="true"/>`（L205）；ground_segmentation / occupancy_grid_map 传入 `use_intra_process=true` + `use_multithread=true`（L235-236、L256-257）——**感知侧官方默认开启** |
| `tier4_universe_launch/tier4_perception_launch/launch/obstacle_segmentation/ground_segmentation/ground_segmentation.launch.py` | L217-218 官方注释：`# cannot use intra process because vector map filter uses transient local.`，该节点显式 `use_intra_process_comms: False`——**官方已知坑：transient_local 与 intra 不兼容** |
| `tier4_universe_launch/tier4_perception_launch/launch/traffic_light_recognition/traffic_light_node_container.launch.py` | `add_launch_arg("use_intra_process", "False")`、`use_multithread` 默认 False（L393-394） |
| `autoware_launch/launch/autoware.launch.xml` | 顶层 launch 给 pointcloud_container 传 `use_multithread=true`；无顶层 use_intra_process arg |

其他相关：`autoware_universe #9117/#9138`——map.launch.xml 的 use_intra_process 因 transient_local 问题被整体移除（https://github.com/autowarefoundation/autoware_universe/issues/9117 、PR #9138）。

### 1.2 官方对 intra 的替代/演进：Agnocast（重点）

`autoware_launch@0.51.0` 的 `pointcloud_container.launch.py` 已集成 agnocast：`autoware_agnocast_wrapper/launch/agnocast_env.launch.py` + `use_agnocast` + 启用时 `LD_PRELOAD=libagnocast_heaphook.so`。
`autoware_core@1.8.0` 中该 wrapper 位于 `common/autoware_agnocast_wrapper/`（raw 已验证存在）；`agnocast_env.launch.py` 事实：`use_agnocast` 由环境变量 `ENABLE_AGNOCAST` 决定，**默认 "0"（关）**；开启后 container_package/executable 换成 `agnocast_components` 容器，否则用 `rclcpp_components` 容器。

- Agnocast = "rclcpp-compatible true zero-copy IPC middleware"（内核模块 + 共享内存，无序列化），支持 **ROS 2 Humble/Jazzy（rclcpp-only）**、Linux 5.x/6.x：https://github.com/autowarefoundation/agnocast （README，2026-11 活跃）
- 论文（ISORC 2025，arXiv:2506.16882）摘要结论："**Agnocast maintains constant IPC overhead regardless of message size**, even for unsized message types"；在 Autoware PointCloud Preprocessing 上 "**16% improvement in average response time and a 25% improvement in worst-case response time**"（https://arxiv.org/abs/2506.16882）
- 官方动机链条（大消息/unsized 类型、QoS 限制）见文档站：https://autowarefoundation.github.io/agnocast_doc/main/ （限制：单 ECU、单 IPC namespace、消息内存布局须逐字节一致、单话题单类型、跨进程域需 opt-in domain bridge）
- ROSCon 2025 Singapore 报告录像：https://vimeo.com/1136159023

### 1.3 Executor 与容器结构

- `nebula_node_container.launch.py`（@0.51.0 L297-305）：`use_multithread=true` 时 `container_executable = component_container_mt`，否则 `component_container`；`autoware.launch.xml` 顶层与 `tier4_perception_component.launch.xml` 均传 `use_multithread=true` → **Autoware 主链路跑在 rclcpp MultiThreadedExecutor 型容器（component_container_mt）里**（与车机"单一 pointcloud_container 混装传感+感知"一致）。
- 回调组语义官方口径（docs.ros.org Humble "About Executors"）：MutuallyExclusive 组内回调不得并行、Reentrant 可并行、不同组之间总可并行；"The Multi-Threaded Executor uses its threads as a pool to process as many callbacks as possible in parallel according to these conditions."（https://docs.ros.org/en/humble/Concepts/Intermediate/About-Executors.html）
- **CallbackIsolatedExecutor（CIE）**：autowarefoundation/callback_isolated_executor，"each CallbackGroup maps to exactly one OS thread"，YAML 按回调组配 SCHED_FIFO / SCHED_RR / SCHED_DEADLINE / CFS + CPU 亲和，"requires no changes to rcl or rclcpp"；Humble 有二进制发布；agnocast 提供 `agnocast::CallbackIsolatedAgnocastExecutor` 联动调度：https://autowarefoundation.github.io/callback_isolated_executor_doc/latest/ （RTAS 2025 WiP 论文 arXiv:2505.06546）
- Autoware launch 内**无** chrt/realtime 配置项（0.51.0 树 grep 未见；实时代际方案即 CIE + agnocast）。

---

## 2. ros2/rclcpp Humble intra-process 已知 bug（大消息 / "回调不再进"）

先决：Humble rclcpp 现行 **16.0.23（2026-11-03）**。以下按与我们症状（intra 开启 + 5.7MB PointCloud2 + 回调只进一次后断流）的贴近度排序：

### 2.1 最接近的三个 issue

1. **ros2/rclcpp#2012 — "MultiThreadedExecutor(MutuallyExclusive) sometimes misses to execute Waitable"**（2022-09 开，2023-03 关）
   - 复现即 intra-process pub/sub；症状原话："sometimes subscription does not call user callback on message"；规避条件："using SingleThreadedExecutor / disable intra-process communication"（与我们的相关性极高）。
   - 根因（评论，Barry-Xu-2018/alsora）：MT executor + MutuallyExclusive 组，一线程处理某 Waitable 时另一线程 `memory_strategy_->clear_handles()` 丢句柄；"intra-process communication is likely the heaviest user of this class"。第三方 roncapat（2022-11）："noticed some callback do not fire under heavy load using multi threaded container and full intra-process solution with a bunch of components"。
   - 修复 PR：**#2109 "Avoid losing waitable handles while using MultiThreadedExecutor"**（merged 2023-03-13 → rolling）。
   - **Humble 状态：GitHub commit search（repo:ros2/rclcpp "2109"）全分支仅命中 rolling 提交 232262c0，Humble 分支未见 backport** → 截至 16.0.23 该修复未落 Humble（建议本机 `git -C <rclcpp> log --oneline --grep=2109 humble` 复核一次）。
   - https://github.com/ros2/rclcpp/issues/2012 、https://github.com/ros2/rclcpp/pull/2109
2. **ros2/rclcpp#2164 — "Trigger the intraprocess guard condition with data"**（backport **#2167 已入 Humble**，commit `5f7485f4`）
   - 原话："if an intraprocess publisher sends all of it's messages before the subscription starts servicing it, then the executor will fail to service the entire queue"（发布方先灌满队列、订阅侧服务不及时 → 队列里还有数据但 executor 不再服务）——与"只进一次后不再进"形态同族；作者注明主要影响 StaticSingleThreadedExecutor。
   - https://github.com/ros2/rclcpp/issues/2164
3. **ros2/rclcpp#2061 — "do not throw exception if trying to dequeue an empty intra-process buffer"**（backport **#2070 已入 Humble**，commit `df08474d`）
   - 生产环境真实出现"对空 IPC 缓冲 take"异常，侧面证明 Waitable/队列失配确实发生；修复改为与非 IPC 一致的容错。
   - https://github.com/ros2/rclcpp/issues/2061

### 2.2 与我们症状相关的其他上游条目

- **rmw_cyclonedds#559 — "Publishing large message blocks all callback groups"**（open）：大消息发布在发送水线（WHC）满时阻塞，同一进程内所有回调组都被卡住——直接对应"感知链慢性饥饿 / CUDA 票据无人消费"形态。https://github.com/ros2/rmw_cyclonedds/issues/559
- **ros2/rclcpp#1722 — "Inter-process communication causes increased latency of intra-process communication"**（open，发起人 mitsudome-r，Autoware 背景；pointcloud_delay_check 复现）：进程外订阅者（rviz / topic hz）会让 intra 延迟大涨（double delivery + executor `execute_subscription` 拷贝）。https://github.com/ros2/rclcpp/issues/1722
- **ros2/rclcpp#2335 — "Disable the loaned messages inside the executor"**（backport **#2364 已入 Humble**，commit `24f059c5`）：executor 侧 loaned message 不安全（rmw_cyclonedds#469：同一段内存被复用，回调持有的旧 shared_ptr 数据被后续消息覆写）。https://github.com/ros2/rclcpp/issues/2335
- **ros2/rclcpp#2291 — "Intra-process Type adaptation failing silently if types mismatch"**：pub 用自定义类型、sub 用 ROS 类型时 intra **静默不投递**（与我们"与 cuda_blackboard 兼容订阅配对后断流"的 TypeAdapter 机制相关候选）。https://github.com/ros2/rclcpp/issues/2291
- **autowarefoundation/cuda_blackboard#12 — "intraprocess communication allowed only with volatile durability"**（open）：cuda_blackboard 侧官方确认 transient_local 与 intra 互斥（引 negotiated 中 `transient_local` 场景）。https://github.com/autowarefoundation/cuda_blackboard/issues/12
- 背景项：#1642（DDS intra 路径两次 memcpy 的 CPU 成本，open）、rmw_cyclonedds#350（loopback 高载丢包，即使 rmem_max=64MB）、rmw_cyclonedds#292（订阅者一多点云 hz 衰减）。

### 2.3 修复落点结论

- Humble 内已含：#2167（2023 H1 patch）、#2070、#2364（2023 H1 patch）。
- Humble 未含（截至 16.0.23）：#2109。→ 车机侧"MT 容器 + intra + 大消息"踩 #2012 类丢回调的风险**上游仍视为未在 Humble 修复**；缓解路径 = 关传感侧大消息 intra（现状）/ 换 Agnocast（0.51.0 已内置，ENABLE_AGNOCAST=1）/ 升级到含 #2109 的发行版（rolling/新发行）。

---

## 3. CycloneDDS 调优（大消息吞吐/延迟）

版本锚点：**Humble 发行 cyclonedds 0.10.5**；以下默认值全部引 0.10.5 手册 `docs/manual/options.md`（raw.githubusercontent.com/eclipse-cyclonedds/cyclonedds/0.10.5/docs/manual/options.md）。HTML 版：https://cyclonedds.io/docs/ 。

| 配置项 | 0.10.5 默认 | 官方语义（摘引） | 对 5.7MB 大消息的建议 |
|---|---|---|---|
| `General/FragmentSize` | **1344 B** | "Samples larger than FragmentSize are fragmented into fragments of FragmentSize bytes each"；DDSI 最小分片 1025B | 5.7MB≈4400 个 1344B 分片，每片均带 RTPS/IP/UDP 开销；lo MTU 65536，单机场景可大幅调大（如 16kB-64kB）减少分片数与 CPU 开销 |
| `General/MaxMessageSize` | **14720 B** | "maximum size of the UDP payload that Cyclone DDS will generate"（单 RTPS 报文，与样本分片独立） | 车机已设 64000B（>默认）；lo 上可再放大以减少 syscall 次数 |
| `General/MaxRexmitMessageSize` | 同上机制 | 重传报文上限 | 可与 MaxMessageSize 同步 |
| `Internal/SocketReceiveBufferSize` | 请求 **1 MiB**、"accepts whatever is available" | 若达不到 min 会报错 | 需先调 OS：`net.core.rmem_max`/`rmem_default` ≥ 10MB（#559 案例 `min=10MB`）；否则高载丢包（rmw_cyclonedds#350 实例） |
| `Internal/Watermarks/WhcHigh` | **500 kB** | "A writer is suspended when the WHC reaches this size"（达线挂起 writer） | 5.7MB 样本远超 500kB → 发布侧频繁 suspend/resume + 重传压力；这是 #559"大消息发布阻塞回调组"的直接机制，大消息场景应上调（如 4-16MB） |
| `Internal/Watermarks/WhcAdaptive` | true | 按重传请求/发送压力自适应调整水线 | 保持默认即可 |
| `Internal/MaxSampleSize` | 2147483647 B | 超限样本丢弃并告警 | 默认放行，无需动 |
| `General/AllowMulticast` | default（有线→true） | 控制 discovery/data 的多播 | 单机 lo 场景可 `false`（全 unicast）减少多播套栈开销 |
| `General/EnableMulticastLoopback` | **true** | "if a node runs only a single Cyclone DDS service and does not host any other DDSI-capable programs, it should be set to **false** for improved performance" | 单容器单 participant 场景官方明示可关 |
| `General/Interfaces/NetworkInterface[@presence_required]` | **true** | "By default all specified network interfaces must be present, if they are missing **Cyclone will refuse to start**" | **eno1 常不插线的坑的官方对应项**：删 eno1 只绑 lo，或对 eno1 设 `presence_required="false"` |
| `General/Interfaces/NetworkInterface[@priority]` | lo=2，其余 0 | 接口按优先级排序 | lo 优先级天然更高 |
| `Internal/SynchronousDeliveryPriorityThreshold` | 0 | 高 transport_priority + latency_budget 达标时由 recv 线程同步投递，降低延迟、牺牲聚合带宽 | 低延迟小消息可选，大消息不建议 |
| `Internal/MultipleReceiveThreads` / `DeliveryQueueMaxSamples` | 有此项（默认单收线程/样本队列深度） | 多核收包并行 | 单机小流量不必动 |

**不存在的配置（澄清）**：`TrafficPriority`、`WorkerThreads`、`MaxMessageSizeOverhead` 在 CycloneDDS 0.10.5 手册中出现次数均为 0（grep 全文）——这些是 Fast DDS 侧概念或误记，不要按名字去找。
**局域单机（无跨机）结论**：有意义 = 只绑 lo + presence_required 处理、EnableMulticastLoopback=false、FragmentSize/MaxMessageSize 增大、rmem_max + SocketReceiveBufferSize、WhcHigh 增大；无意义 = 多播路由/跨机 QoS/接口优先级精细调。

---

## 4. Jetson AGX Orin 上跑 Autoware 的公开部署/评测

**结论：官方级（Autoware 官方文档/官方博客带 CPU/GPU 利用率的评测）公开数据稀缺，未找到 TIER IV 官方"Autoware×Jetson AGX Orin"利用率数字。如实如下：**

- Autoware 官方安装文档目标平台为 x86_64 Ubuntu 22.04（docs.autowore.org 安装页），无官方 Jetson/ARM 支持章节。
- 社区项目：
  - **LiZheng1997/Autoware.universe-with-carla-0.9.15**：Jetson Orin Developer Kit 上部署 Autoware.universe(v1.0)+CARLA 0.9.15（TUM bridge，关联论文 arXiv:2402.11239），README 未给利用率数字：https://github.com/LiZheng1997/Autoware.universe-with-carla-0.9.15
  - **shikishima-TasakiLab/autoware-jetson-docker**：Autoware on Jetson（AGX Xavier，docker 化）：https://github.com/shikishima-TasakiLab/autoware-jetson-docker
- 学术（均未在摘要公布 Jetson 型号/利用率）：
  - arXiv:2603.21926 "Disengagement Analysis and Field Tests of a Prototypical Open-Source Level 4 ADS"：Autoware 系统实车 236 km / 26 趟 / 30 次接管，感知类原因占 40%——可作为"感知链饥饿是共性痛点"佐证（硬件型号未公布）。
  - arXiv:2602.07984（DMAVA）、arXiv:2506.16882（agnocast，Autoware PointCloud preprocessing IPC 评测）等。
- 提醒：TIER IV×NVIDIA 合作指的是车规 **DRIVE Orin** 平台（非 Jetson AGX Orin），两者性能口径不可互推。

---

## 5. Isaac ROS 在 AGX Orin 的官方 benchmark（GPU 预处理省 CPU 的参考）

来源：NVIDIA Isaac ROS 文档站 Performance Summary（release-5.0）：https://nvidia-isaac-ros.github.io/performance/index.html
方法论原话："Average fps is computed over five runs, discarding the minimum and maximum."（官方页只给吞吐/延迟，**不给 CPU/GPU 利用率占比**——如实注明）

| 节点/Graph（平台：AGX Orin） | 吞吐 | 30Hz 帧延迟 |
|---|---|---|
| **Rectify Node, 1080p** | **1220 fps** | **0.28 ms** |
| **DNN Image Encoder Node, 1200p** | **423 fps** | **4.5 ms** |
| TensorRT Node (PeopleSemSegNet), 544p | 481 fps | 1.5 ms |
| TensorRT Node (DOPE), VGA | 47.4 fps | 1.9 ms |
| Stereo Disparity Node, 1080p | 124 fps | 8.6 ms |
| H.264 Encoder (P-frame), 1080p | 463 fps | 11 ms |
| DetectNet Object Detection Graph, 544p | 73.5 fps | 15 ms |
| RT-DETR Object Detection Graph, 720p | 87.3 fps | 13 ms |

- 这些节点经 NITROS（type adaptation/negotiation + GPU 0-copy 传输）实现，与 cuda_blackboard 同类思路。
- 解读边界：Rectify 1220fps / DNN Image Encoder 423fps 说明本平台 GPU 承担 resize/rectify/encoder 类预处理在吞吐上有 10 倍以上余量；"省 CPU"的机制成立（GPU 化 + 零拷贝传输），但官方页未给 CPU 核占用百分比，不能直接换算"省多少核"。

---

## 6. TensorRT/DLA on Orin（R36 下支持状态与限制）

- **DLA 支持层与限制**（NVIDIA TensorRT 官方文档，当前版本 11.4.1，页面更新 2026-10-28；同页注明 DLA 支持 "NVIDIA Jetson AGX Orin when using NVIDIA JetPack 7.2.2 or later"）：
  - 支持：Convolution/FullyConnected/Deconvolution（FP16、INT8）、Pooling、Activation（ReLU/Sigmoid/TanH/ClippedReLU/LeakyReLU）、ElementWise（Sum/Sub/Product/Max/Min/Div/Pow）、Scale、Concatenation、Softmax（**仅 Orin**）、Resize、Reduce（仅 MAX）、Shuffle、Slice（仅静态）、LRN（仅 ACROSS_CHANNELS）、Unary（部分）、Comparison。
  - 硬限制摘引：max batch 4096；非批维度 8192；"**DLA does not support dynamic dimensions**, so the profile's min, max, and opt values must be equal"；每核并发 loadable 上限 16；Deconv "padding must be 0"、不支持 grouped/dilated；卷积 kernel≤32、stride≤8；Conv CBUF bank 超限即不落 DLA。
  - 注意事项：R36/JP6.x 配套 TensorRT 10.3，旧版归档页（tensorrt-10.3.0 等 URL 模式）已 404，未取到 10.3 存档链接；10.x 时代矩阵与上表基本一致，但以本机 `trtexec`/`dpkg -l | grep tensorrt` 版本对应的文档为准。
  - 来源：https://docs.nvidia.com/deeplearning/tensorrt/latest/inference-library/dla-layer-restrictions.html （及 work-with-dla.html）
- **Orin DLA 规格**（NVIDIA Jetson Orin 产品页）：NVDLA v2，"92 SPARSE INT8 TOPs | 46 DENSE INT8 TOPs"（max 1.4GHz）；DLA 只支持 FP16/INT8（无 FP32）。https://www.nvidia.com/en-us/autonomous-machines/embedded-systems/jetson-orin/
- **FP16/INT8 加速比**：
  - 官方规格理论比：GPU Tensor Core "78 SPARSE FP16 TFLOPs | 39 DENSE FP16 TFLOPs" vs "156 SPARSE INT8 TOPs | 78 DENSE INT8 TOPs" → **INT8:FP16 = 2:1（峰值口径）**。
  - NVIDIA 未发布统一的"检测类网络 INT8 vs FP16 实测加速比"官方数字（TRT Best Practices 页无量化表述，已核查）；elinux Jetson Zoo 对 Orin 检测网络的收录极少（页面仅 6 处 Orin 提及，未取到可用行）。**不编造具体倍数**：常见经验区间 1.3-2x（视层数/带宽瓶颈），仅作经验值，无官方出处。
  - 对本车机的含义：TL 检测/分类已 fp16，继续 INT8 增益理论上限 2x；把整网落 DLA 的收益主要是腾出 GPU SM 给主感知链，但需对照上方 DLA 层限制逐层核对（尤其 dynamic shape、deconv、Slice/Resize 变体）。

---

## 7. Jetson 系统调优实践

### 7.1 jetson_clocks 与 DVFS（官方 Jetson Linux R36.4.3 Developer Guide）

- "The **jetson_clocks**.sh script **maximizes** a Jetson Orin performance by **setting the static maximum frequencies** of the CPU, GPU and EMC clocks."；"The maximum clock frequency is defined by nvpmodel power modes."（即：锁 CPU/GPU/EMC 到该 power mode 允许的最大频——锁频消除 DVFS 升降频带来的时延抖动，官方机制描述）
- MAXN 注意："The MAXN mode is an unconstrained power mode ... **does not guarantee the best performance** for all use cases because **hardware throttling is engaged when the total module power exceeds the TDP budget**."
- DVFS：Orin 每 CPU 一个 NAFLL（"configured for Adaptive Voltage and Frequency Scaling (AVFS)"）；"CPU thermal management, however, can override the target frequency of cpufreq." → 不锁频时 CPU 频率随负载/温度动态变化，是回调耗时抖动的直接来源之一。
- 来源：https://docs.nvidia.com/jetson/archives/r36.4.3/DeveloperGuide/SD/PlatformPowerAndPerformance/JetsonOrinNanoSeriesJetsonOrinNxSeriesAndJetsonAgxOrinSeries.html （Platform Power and Performance 章）
- 对照车机现状：MAXN 已设但 jetson_clocks 未开 → 频率仍由 schedutil 动态调节，"感知链慢性饥饿"期间低频运行会放大回调抖动；开启 jetson_clocks 是低成本、官方支持的稳频手段（代价：功耗/发热，需在车上验证 TDP 预算）。

### 7.2 CPU governor（官方）

- "The default CPU frequency governor is **schedutil** ... primarily aimed at **power saving**."
- "If your tasks are under performing with this governor, consider optimizing the CPU frequency scaling behavior using **uclamp** through the cgroup interface or **switching the cpufreq governor to performance**."（官方给的两个替代方向）
- 同上来源。

### 7.3 IRQ 亲和性

- Jetson Linux 官方文档未提供统一的 IRQ 亲和性调优指南（本次未检索到官方页面，如实说明）。用户态等效方案见 7.4（CIE per-callback CPU 亲和）。

### 7.4 ROS 2 Humble executor/回调组最佳实践（官方）

- 回调组语义（docs.ros.org Humble About Executors）："Mutually exclusive: Callbacks of this group must not be executed in parallel. Reentrant: Callbacks of this group may be executed in parallel. Callbacks of different callback groups may always be executed in parallel. The Multi-Threaded Executor uses its threads as a pool..."（https://docs.ros.org/en/humble/Concepts/Intermediate/About-Executors.html）
- 结合 §2：**MT executor + 默认（MutuallyExclusive）回调组 + intra Waitable 是已知丢回调组合**（#2012，Humble 未修）——大话题订阅应入独立回调组或独立容器。
- Autoware 生态的实时代际方案：CallbackIsolatedExecutor（每回调组一线程 + YAML 配 SCHED_FIFO/RR/DEADLINE/CFS/亲和，https://autowarefoundation.github.io/callback_isolated_executor_doc/latest/ ）；agnocast 联动（§1.2）。Autoware 官方 launch 无 chrt 配置。

---

## 8. 内存带宽（大消息 memcpy 的物理锚点）

- **AGX Orin 64GB：204.8 GB/s**（"64GB 256-bit LPDDR5"，NVIDIA Jetson Orin 产品页，https://www.nvidia.com/en-us/autonomous-machines/embedded-systems/jetson-orin/ ；datasheet 同口径）
- 机制含义：DDS 全序列化路径实测 34.2%/核@83MB/s，距 204.8 GB/s 物理带宽有 3 个数量级差距——瓶颈不在内存带宽本身，而在**单核（A78AE）上串行执行的多轮序列化/反序列化 + memcpy 次数**；这正是 intra（1.1%/核）与 Agnocast（零拷贝、IPC 开销与消息大小无关，§1.2）能大幅省 CPU 的原因。
- 附 GPU/DLA 口径（同页）：1792-core Ampere GPU、56 Tensor Cores；页显示 "248 SPARSE INT8 TOPs"（另有 275 TOPS 为 64GB 版常见宣传口径，两数字并存、以 datasheet 为准）；CPU 核数页面按模块分档展示（64GB 版 datasheet 为 12 核 A78AE，本次抓取页未直接显示 64GB 行，注明待 datasheet 核对）。

---

## 未决项 / 本机复核清单

1. 本机 humble rclcpp 源码（若有）：`git log --grep=2109` 确认 #2109 缺席（网络侧 commit search 已支持此结论）。
2. datasheet 核对 12 核 / 275 TOPS 口径：https://developer.nvidia.com/embedded/downloads
3. 若走 Agnocast：内核模块对 TZTEK 定制内核 5.15.148 的适配（agnocast 要求可加载内核模块，需本地出 .ko）。
4. CycloneDDS 调参前后用 `tools/lidar_clock_verdict.py`/录包 δ 报告同口径复测。

## 主要来源索引

- ros2/rclcpp：#2012/#2109、#2164/#2167、#2061/#2070、#2335/#2364、#2291、#1722、#1642；ros2/rmw_cyclonedds：#559、#350、#292、#469
- autowarefoundation/autoware_launch tag 0.51.0（101 个 launch 文件逐一 grep）、autoware_core 1.8.0 `common/autoware_agnocast_wrapper`、autowarefoundation/agnocast README 与 docs、callback_isolated_executor docs、cuda_blackboard#12、autoware_universe#9117/#9138
- Eclipse CycloneDDS 0.10.5 manual options.md（rosdistro humble/distribution.yaml 确认 0.10.5-2）
- NVIDIA：Jetson Linux R36.4.3 Developer Guide（Platform Power and Performance）、Jetson Orin 产品页、TensorRT latest 文档（DLA layer restrictions / best practices）、Isaac ROS performance 页
- ROS 2 Humble docs（About Executors）；arXiv：2506.16882（agnocast/ISORC25）、2505.06546（RTAS25 WiP）、2603.21926（field tests）、2602.07984（DMAVA）
