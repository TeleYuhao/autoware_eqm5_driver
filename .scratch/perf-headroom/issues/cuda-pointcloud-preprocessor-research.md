# cuda_pointcloud_preprocessor / cuda_blackboard 上游调查（纯网络取证）

- 调查日期：2026-11-05
- 调查人：agent（纯网络调查，未改本机除本文件外任何东西）
- 对照环境：Jetson AGX Orin 64GB / JP6.2 (R36.4.7, 5.15.148-tegra)；Autoware Universe **0.51.0**（2026-05-01）+ autoware_core 1.8.0 + agnocast 2.3.3 + RMW cyclonedds
- 上游现状（调查时）：universe 最新 release 0.53.2，main 包版本 0.53.0；cuda_blackboard 0.5.0；autoware_cuda 1.0.0
- 取证方式：GitHub REST API（匿名）+ raw.githubusercontent.com + PR/issue 全文抓取；所有结论附链接；查不到的明确写"查不到"

---

## 0. 结论速览（先回答三个关键问题）

1. **CUDA concat 存在**：`cuda_concatenate_and_time_sync_node`，由 PR [#10300](https://github.com/autowarefoundation/autoware_universe/pull/10300) 于 **2025-04-22 合入**，首个发布版本 **0.45.0（2025-05-22）**。**本车 0.51.0 tag 已包含**（`sensing/autoware_cuda_pointcloud_preprocessor/src/cuda_concatenate_data/` 四个源文件齐全，与本地 checkout 核实一致），**无需 backport**。
2. **AGX Orin 实测**：引入 PR 的 benchmark 数据是 **RTX 4060 笔记本 GPU**（非 Orin）；AGX Orin 上只找到**功能级验证**（PR #13301："All pass on an AGX Orin (JetPack 6.2, CUDA 12.6, sm_87)"，无 benchmark）。**上游不存在 Orin CPU 占用的官方实测数字**。
3. **维护活跃**：该包近 7 个月（2026-04-21 → 2026-11-04）有 **21 个 commit**、4 个相关 open PR（含新算子），NVIDIA/TIER IV 多人维护，**仍在活跃维护**。

---

## 1. 仓库与版本地图

| 包 | 0.51.0（本车） | main / 最新 | 证据 |
|---|---|---|---|
| `autoware_cuda_pointcloud_preprocessor` | universe `sensing/` 下，版本 0.51.0 | universe `sensing/` 下，版本 0.53.0（universe release 0.53.2） | [package.xml@0.51.0](https://github.com/autowarefoundation/autoware_universe/blob/0.51.0/sensing/autoware_cuda_pointcloud_preprocessor/package.xml) / [@main](https://github.com/autowarefoundation/autoware_universe/blob/main/sensing/autoware_cuda_pointcloud_preprocessor/package.xml) |
| `cuda_blackboard` | **独立仓库** [autowarefoundation/cuda_blackboard](https://github.com/autowarefoundation/cuda_blackboard)，universe 0.51.0 钉扎 **0.3.0**（release 2026-01-22） | 同仓库 **0.5.0**（release 2026-10-27） | [build_depends_stable.repos@0.51.0](https://github.com/autowarefoundation/autoware_universe/blob/0.51.0/build_depends_stable.repos)（`universe/external/cuda_blackboard: version: 0.3.0`）/ [@main](https://github.com/autowarefoundation/autoware_universe/blob/main/build_depends_stable.repos)（`core/cuda/cuda_blackboard: version: 0.5.0`）/ [releases](https://github.com/autowarefoundation/cuda_blackboard/releases) |
| `autoware_cuda_utils` | **当时还在 universe 内**：`sensing/autoware_cuda_utils`，版本 0.51.0 | **已移入独立仓库** [autowarefoundation/autoware_cuda](https://github.com/autowarefoundation/autoware_cuda)（"CUDA and TensorRT base packages for Autoware Core"），v1.0.0（2026-10-30），changelog 明言"moved out of autoware_universe into autoware_cuda"，迁移跟踪 [autoware#7340](https://github.com/autowarefoundation/autoware/issues/7340) | [package.xml@0.51.0](https://github.com/autowarefoundation/autoware_universe/blob/0.51.0/sensing/autoware_cuda_utils/package.xml) / [autoware_cuda_utils CHANGELOG 1.0.0](https://github.com/autowarefoundation/autoware_cuda/blob/main/autoware_cuda_utils/CHANGELOG.rst)；main 侧 `sensing/autoware_cuda_utils` 已 404 |
| `autoware_cuda_dependency_meta` | universe `common/autoware_cuda_dependency_meta`，版本 0.51.0 | autoware_cuda 仓库内 | [package.xml@0.51.0](https://github.com/autowarefoundation/autoware_universe/blob/0.51.0/common/autoware_cuda_dependency_meta/package.xml) / [autoware_cuda 仓库树](https://github.com/autowarefoundation/autoware_cuda/tree/main/autoware_cuda_dependency_meta) |
| `negotiated`（osrf） | `eac198b` | `eac198b`（两版相同） | build_depends_stable.repos 两个版本对比 |
| `managed_transform_buffer` | 0.2.0 | （main 钉扎见 repos 文件） | build_depends_stable.repos@0.51.0 |

结论：**0.51.0 → main 之间，CUDA 传感包本体没有换仓库**；换仓库的是 `autoware_cuda_utils`/`autoware_cuda_dependency_meta`（2026-10-30 才移入 autoware_cuda 1.0.0）。autoware_core 1.8.0 与 1.10.0 都**不含**任何 cuda 包（core 仓库树核对为空），CUDA 基建从不属于 core 仓库本体。

---

## 2. CUDA 算子矩阵

包 README（[main](https://github.com/autowarefoundation/autoware_universe/blob/main/sensing/autoware_cuda_pointcloud_preprocessor/README.md)，0.51.0 同文）列出 4 个节点；结合 CHANGELOG 与 src 目录（`cuda_concatenate_data` / `cuda_downsample_filter` / `cuda_outlier_filter` / `cuda_pointcloud_preprocessor`，0.51.0 与 main 均同构）：

| CPU 包（autoware_pointcloud_preprocessor）算子 | CUDA 对应 | 状态 | 引入 PR / 版本 |
|---|---|---|---|
| crop_box_filter（自车/后视镜多框） | **融合**进 `cuda_pointcloud_preprocessor` 单节点（非独立算子） | ✅ 0.43.0 起 | [#9454](https://github.com/autowarefoundation/autoware_universe/pull/9454) → 0.43.0 (2025-03-21)；独立 standalone 版见 open [#13301](https://github.com/autowarefoundation/autoware_universe/pull/13301) |
| distortion_corrector | **融合**进同上节点 | ✅ 0.43.0 | #9454 |
| ring_outlier_filter | **融合**进同上节点 | ✅ 0.43.0 | #9454 |
| voxel_grid_downsample_filter | `cuda_voxel_grid_downsample_filter` | ✅ | 0.45.0 [#10566](https://github.com/autowarefoundation/autoware_universe/pull/10566) "accelerate voxel filter"（0.46.0, 2025-06-20 发布） |
| polar_voxel_outlier_filter | `cuda_polar_voxel_outlier_filter` | ✅ 0.48.0 | [#11122](https://github.com/autowarefoundation/autoware_universe/pull/11122) (0.48.0, 2025-11-18) |
| polar_voxel_noise_filter | （CPU 0.52.0 新增的对应 CUDA 版） | ✅ 0.52.0 | [#12496](https://github.com/autowarefoundation/autoware_universe/pull/12496) (0.52.0, 2026-06-30) |
| **concatenate_data / concatenate_and_time_sync** | **`cuda_concatenate_and_time_sync_node`** | ✅ **存在，0.45.0 起；0.51.0 已含** | [#10300](https://github.com/autowarefoundation/autoware_universe/pull/10300)（合入 2025-04-22）→ 0.45.0 (2025-05-22)；依赖模板化重构 [#10298](https://github.com/autowarefoundation/autoware_universe/pull/10298) |
| random downsample（standalone） | open PR 拟新增 | ⏳ open | [#13301](https://github.com/autowarefoundation/autoware_universe/pull/13301) |
| subsample 类（README "Future extensions"） | 无 CUDA 版 | ❌ 上游明示未实现 | 包 README |

**要点**：CUDA 版没有把 crop/undistort/ring-outlier 做成独立节点，而是**逐雷达融合成一个预处理节点**（上游示例拓扑：每台雷达一个 `cuda_pointcloud_preprocessor` → 各自输出 cuda_blackboard 消息 → 一个 `cuda_concatenate_and_time_sync_node`）。本车"crop_box×2 + ring_outlier（CPU）→ CPU concat"的拓扑若要上 CUDA 链，等价重构是"每雷达 `cuda_pointcloud_preprocessor`（吃 CPU PointCloud2，内部 H2D）→ CUDA concat"。

---

## 3. PR 时间线（本包相关，全部带链接）

| PR | 标题（缩写） | 合入 | 首个发布版本 | 备注 |
|---|---|---|---|---|
| [#9454](https://github.com/autowarefoundation/autoware_universe/pull/9454) | a cuda-accelerated pointcloud preprocessor | 2025-03-18 | 0.43.0 (2025-03-21) | 包首发；knzo25 (TIER IV)；2024-11-25 创建；benchmark 见 §6 |
| [#9453](https://github.com/autowarefoundation/autoware_universe/pull/9453) | lidar_centerpoint 接 cuda_blackboard | 2025-03-30 | — | GPU 感知消费者开端 |
| [#10298](https://github.com/autowarefoundation/autoware_universe/pull/10298) | concat 模板化重构（CPU 包） | 2025-04-22 | — | 为 #10300 铺路 |
| [#10300](https://github.com/autowarefoundation/autoware_universe/pull/10300) | **pointcloud concatenation（CUDA 版）** | **2025-04-22** | **0.45.0 (2025-05-22)** | ★ CUDA concat 引入 PR |
| [#10566](https://github.com/autowarefoundation/autoware_universe/pull/10566) | accelerate voxel filter | 2025-06 | 0.46.0 (2025-06-20) | |
| [#10812](https://github.com/autowarefoundation/autoware_universe/pull/10812) | agnocast 支持 | 2025-06 | 0.46.0 | `ENABLE_AGNOCAST=1` 编译开关（[#11255](https://github.com/autowarefoundation/autoware_universe/pull/11255)，0.48.0） |
| [#11122](https://github.com/autowarefoundation/autoware_universe/pull/11122) | cuda polar voxel filter | 2025-11 | 0.48.0 (2025-11-18) | |
| [#11714](https://github.com/autowarefoundation/autoware_universe/pull/11714) | timestamp 精度修复 | 2025-12 | 0.49.0 (2025-12-30) | |
| [#11766](https://github.com/autowarefoundation/autoware_universe/pull/11766) | cropbox negative option（对齐 CPU 版） | 2026-02 | 0.50.0 (2026-02-14) | |
| [#12194](https://github.com/autowarefoundation/autoware_universe/pull/12194) | CUDA 12.0+ 构建兼容、恢复 Turing | 2026-05 前 | 0.51.0 (2026-05-01) | 本车可编译的兼容线 |
| [#12493](https://github.com/autowarefoundation/autoware_universe/pull/12493) | 缺失初始化修复 | 2026-04-21 | 0.51.0 | 0.51.0 内最后一个修复 |
| [#12496](https://github.com/autowarefoundation/autoware_universe/pull/12496) | polar voxel **noise** filter | 2026-06 | 0.52.0 (2026-06-30) | 新算子 |
| [#12799](https://github.com/autowarefoundation/autoware_universe/pull/12799) | 把节点 CUDA stream 交给 cuda_blackboard | 2026-06-30 | 0.52.0 | **依赖 cuda_blackboard ≥0.4.0 的 user_stream API** |
| [#12872](https://github.com/autowarefoundation/autoware_universe/pull/12872) | 抽出 matching policy / rename collector matcher | 2026-07-28 | 0.53.0 | 重命名级重构 |
| [#12873](https://github.com/autowarefoundation/autoware_universe/pull/12873) | concatenation core 去 ROS 运行时化 | 2026-10-15 | 0.53.0 之后（main） | CombineCloudHandler 构造签名改变 |
| [#13134](https://github.com/autowarefoundation/autoware_universe/pull/13134) / [#13135](https://github.com/autowarefoundation/autoware_universe/pull/13135) / [#13136](https://github.com/autowarefoundation/autoware_universe/pull/13136) | 启动时固定 GPU 缓冲 / 去除每帧 thrust 分配 / 队列上界重构 | 2026-08-25~31 | 0.53.0 | 预处理节点性能/抖动 |
| [#13157](https://github.com/autowarefoundation/autoware_universe/pull/13157) | 检查 CUDA launch 状态，防错误跨节点泄漏 | 2026-08-25 | 0.53.0 | 修复"未检查错误导致整个 component container 被 abort"（0.51.0 存在此风险） |
| [#13287](https://github.com/autowarefoundation/autoware_universe/pull/13287) | concat 输出缓冲 × 雷达数过分配修复 | 2026-09-01 | 0.53.0 | changelog 含 X2 平台 8 雷达实测（§6） |
| [#13318](https://github.com/autowarefoundation/autoware_universe/pull/13318) | 同步回发云戳改用 oldest_stamp | 2026-09-03 | 0.53.0 | 与 CPU 版对齐 |
| [#13412](https://github.com/autowarefoundation/autoware_universe/pull/13412) | 按 ring 顺序处理替代 organized 布局 | 2026-09-23 | 0.53.0 | 预处理性能 |
| [#13301](https://github.com/autowarefoundation/autoware_universe/pull/13301) | standalone CUDA crop box + random downsample | **open**（2026-08-31 起） | 未发布 | **AGX Orin 功能测试证据来源** |
| [#13323](https://github.com/autowarefoundation/autoware_universe/pull/13323) / [#13324](https://github.com/autowarefoundation/autoware_universe/pull/13324) | 输出点类型可配 XYZIRCT（预处理 / concat） | **open**（2026-09-03 起） | 未发布 | #13324 指出 **CUDA concat 现版把 point_step≠16 的输入读错**（main 仍如此） |
| [#12874](https://github.com/autowarefoundation/autoware_universe/pull/12874) | concat core 的 Python 绑定 | open | 未发布 | 与本包共用的核心 |

---

## 4. cuda_blackboard 机制（README + 0.3.0/0.5.0 源码双重验证）

来源：[cuda_blackboard README (main)](https://github.com/autowarefoundation/cuda_blackboard/blob/main/README.md)、[0.3.0 树](https://github.com/autowarefoundation/cuda_blackboard/tree/0.3.0)（本车版本）与 main 的 `src/cuda_blackboard_publisher.cpp`、`include/cuda_blackboard/cuda_blackboard.hpp` 逐版本对照。

### 4.1 零拷贝怎么实现
- **不是 CUDA IPC，也不是裸指针跨进程传递**。进程内单例 `CudaBlackboard<T>`（一张字典：`producer_name → data`、`instance_id → data`，带 mutex）。
- 发布 = 把**设备指针**注册进本进程 blackboard 拿到 `instance_id`，ROS 话题（`<topic>/cuda`，negotiated 协商出来的通道）上实际传输的只是 `std_msgs::UInt64` 的 UID；订阅者收到 UID 后 `queryData(instance_id)` 直接拿本进程内的设备指针。**零拷贝只在同进程（component container 内 intra-process）成立**。
- `CudaImage`/`CudaPointCloud2` 继承对应 sensor_msgs 类型、`data` 字段指向 device memory；配合 REP2007 type adaptation，传统 ROS 订阅者仍可订阅原话题（自动 D2H 转换）。
- 发布/订阅用 [osrf/negotiated](https://github.com/osrf/negotiated)（钉扎 `eac198b`）做类型协商，ROS 订阅者↔CUDA 发布者、CUDA 订阅者↔ROS 发布者都能自动回退转换（H2D/D2H）。

### 4.2 tickets 与"无人消费"行为（对照本车实测 0.4–1.3 条/s）
- tickets = blackboard 通道的 **intra-process 订阅数**；每次 `queryData` 减 1，减到 0 即从 blackboard erase；同一 producer 再次插入会先删旧条目 → **内存有界，机制上不存在泄漏**。
- **关键源码事实（0.3.0 与 0.5.0 一致）**：`publish()` 中 `publish_blackboard_msg = negotiated_cuda && tickets > 0` —— **tickets=0（无 CUDA 订阅者）时根本不注册 blackboard、也不发 UID**，消息对象析构直接还显存；只有当存在传统 ROS 订阅者时才走 `publish_compatible()`：**在发布者进程内做 D2H**（`convert_to_ros_message`）再发普通 ROS 消息。
- 因此"cuda_blackboard 消息 0.4–1.3 条/s 无人消费"**不是泄漏**：若真无任何订阅者，上游什么都不发。观察到的稀疏消息最可能是（a）某个间歇连接的传统订阅者（rviz/诊断/临时 `ros2 topic hz`）触发 D2H 回退路径，或（b）协商状态切换期间的残留话题。排查建议：`ros2 topic info` 查订阅数、查 negotiated 协商结果、确认无探针在订 `<topic>/cuda`。

### 4.3 内存管理（0.3.0 vs 0.5.0 差异，对本车重要）
- **0.3.0（本车）**：`make_unique` = **同步 `cudaMalloc`**，`CudaDeleter` = **同步 `cudaFree`**（[0.3.0 cuda_unique_ptr.hpp](https://github.com/autowarefoundation/cuda_blackboard/blob/0.3.0/include/cuda_blackboard/cuda_unique_ptr.hpp)）。无进程级池 → 每帧分配/释放都有同步开销（延迟抖动源），但绝不会"攒着不还"。
- **0.5.0（main）**：新增 `CudaMemPoolContext` 进程级池：allocation/free 两条非阻塞流、`cudaMallocFromPoolAsync`/`cudaFreeAsync`、release threshold 默认 **1 GiB**（env `CUDA_BLACKBOARD_MEM_POOL_RELEASE_THRESHOLD_MB` 可调）、`ready_event`+`user_stream` 做消费-释放排序（[main cuda_mem_pool_context.cpp](https://github.com/autowarefoundation/cuda_blackboard/blob/main/src/cuda_mem_pool_context.cpp)）。README 明确给出**失败模式**：不传 `user_stream` 且消费流是 `cudaStreamNonBlocking` 且回调内不同步时，回退到 legacy default stream 的事件**静默失效**，可能提前复用缓冲造成偶发数据损坏。0.3.0 无此机制，正确性依赖"回调返回前消费流已同步"——0.51.0 的 concat handler 末尾统一 `cudaStreamSynchronize`，满足。

### 4.4 跨进程/跨机约束
- **必须同进程**（README Limitations 原文："all nodes must reside in the same process"，即 component container）；跨进程收到的 UID 在对方进程 blackboard 里查无此物；跨 ECU/跨 GPU 不可用。且 `use_intra_process_comms` 不能全局 true，需按订阅单独开启（[cuda_blackboard issue #12](https://github.com/autowarefoundation/cuda_blackboard/issues/12) 另记录 volatile durability 限制）。
- **对本车含义**：cuda 链（preproc→concat→ground_segmentation_cuda）必须放进**同一个 component container**；cyclonedds RMW 只承担 UID/控制面消息，大点云不再走 DDS——这正是消除"传感链内部 DDS 搬运吃 1 核"的上游对应设计。

---

## 5. 接口等价性：CUDA concat 能否替代 CPU concatenate_data（0.51.0 源码逐项对比）

源码依据：[0.51.0 cuda_concatenate_and_time_sync_node.cpp](https://github.com/autowarefoundation/autoware_universe/blob/0.51.0/sensing/autoware_cuda_pointcloud_preprocessor/src/cuda_concatenate_data/cuda_concatenate_and_time_sync_node.cpp)、`cuda_cloud_collector.cpp`、`cuda_collector_matching_strategy.cpp`、[cuda_combine_cloud_handler.cpp](https://github.com/autowarefoundation/autoware_universe/blob/0.51.0/sensing/autoware_cuda_pointcloud_preprocessor/src/cuda_concatenate_data/cuda_combine_cloud_handler.cpp)（本地 checkout 与上游 0.51.0 tag 一致）。

| 维度 | CPU concatenate_data | CUDA concat @0.51.0 | 等价性判定 |
|---|---|---|---|
| 时间同步/匹配 | Naive / Advanced matching + noise_window | **同一套**：`NaiveMatchingStrategy<CudaPointCloud2Traits>` 与 `AdvancedMatchingStrategy<CudaPointCloud2Traits>` 直接实例化自 CPU 包共享头 `collector_matching_strategy.hpp`；combine 阶段同样消费 `AdvancedCollectorInfo.noise_window` | ✅ **逐字等价**（shared code，非重写） |
| 参数 | concatenate_and_time_sync_node.param.yaml | launch 默认**直接复用 CPU 包同名 param 文件**（[0.51.0 launch](https://github.com/autowarefoundation/autoware_universe/blob/0.51.0/sensing/autoware_cuda_pointcloud_preprocessor/launch/cuda_concatenate_and_time_sync_node.launch.xml)） | ✅ 参数兼容，`matching_strategy.type: advanced` + noise_window 原样生效 |
| TF 变换（4 台雷达 frame→base_link） | managed_tf_buffer 查 output_frame | 同样 `managed_tf_buffer_->getTransform(output_frame_, cloud->header.frame_id, node_.now(), 1.0s)`：**CPU 端查矩阵、GPU 端 `transform_launch` 逐点应用** | ✅ 等价；⚠️ 差异：0.51.0 **TF 查不到时静默用单位阵**（main 已改为丢弃该源并记 `STATUS_INVALID`，见 §8） |
| 运动补偿 | `compute_transform_to_adjust_for_old_timestamp(oldest, cloud)` | 同一共享函数，`is_motion_compensated_` 时按 topic 叠加 | ✅ 等价（本车 `is_motion_compensated=false`，两边行为一致） |
| 点云字段 | 任意（CPU 版有宽松 fallback） | 输入按 16B `PointXYZIRC` 布局直读；**输出固定 `PointXYZIRC`**（x,y,z,intensity,return_type,channel），`ring`/`time` 字段**丢弃**；`is_dense=true`、1×N | ⚠️ **主要不等价点**：Vanjee 驱动的 `x,y,z,intensity,ring,time` 不能直喂；上游预期输入是 `autoware::point_types::PointXYZIRCAEDT`（由每雷达 `cuda_pointcloud_preprocessor` 消费转换，见 [docs](https://github.com/autowarefoundation/autoware_universe/blob/main/sensing/autoware_cuda_pointcloud_preprocessor/docs/cuda-pointcloud-preprocessor.md)）。#13324 另指出 point_step≠16 会被误读（open） |
| 输出点数/组织 | 1×N，stamp=oldest | 1×N，stamp=oldest_stamp（0.51.0 即如此）；`output_info`（ConcatenatedPointCloudInfo）同 CPU | ✅ 等价 |
| publish_synchronized_pointcloud（per-topic 回发） | 支持 | 支持（GPU D2D 拷贝/反变换）；⚠️ 0.51.0 per-topic 用各自戳，#13318（0.53.0）改对齐 oldest_stamp | ✅ 功能等价，时间戳语义有已知差异 |
| **输入消息类型** | CPU `sensor_msgs::PointCloud2` | **仅 `cuda_blackboard::CudaBlackboardSubscriber<CudaPointCloud2>`（GPU）** | ❌ **硬性前置**：4 路输入必须已是 GPU 消息 → 必须把每雷达链改成发 cuda 类型（`cuda_pointcloud_preprocessor` 或 H2D 适配节点），且与 concat 同进程同容器 |
| 看门狗/timeout 语义 | timeout_sec 等 | 同参数文件，共享 collector 超时逻辑 | ✅ |

**结论**：算法/匹配/TF/运动补偿层面等价（共享同一模板实现）；不等价的是**输入侧（GPU-only）与字段布局（XYZIRC 固定输出）**。对"用 CUDA concat 消掉传感链 DDS 搬运"这个目标，上游设计正是按此用途构建（sample_sensor_kit_launch 接线见 [#111](https://github.com/autowarefoundation/sample_sensor_kit_launch/pull/111)）。

---

## 6. 数据流方向（入口 H2D / 出口 D2H 落点）

- **入口确认收 CPU PointCloud2**：`cuda_pointcloud_preprocessor` 输入为 `sensor_msgs::PointCloud2`（[docs](https://github.com/autowarefoundation/autoware_universe/blob/main/sensing/autoware_cuda_pointcloud_preprocessor/docs/cuda-pointcloud-preprocessor.md)），H2D 在节点内完成；#9454 benchmark 标注 3.08ms 中 **2.03ms 是 H2D 拷贝**。
- **链内**（preproc → concat → cuda 下游）：全程 device memory，DDS 只传 UID（uint64），无点云搬运。
- **出口 D2H 落点 = 发布者进程**：存在传统 ROS 订阅者时，`CudaBlackboardPublisher::publish_compatible()` 在**发布节点进程内**做 `convert_to_ros_message`（即 GPU→CPU 下载），之后按普通 ROS 消息分发。CPU 消费者（euclidean_cluster、compare_map_segmentation、rviz 等）不感知此事。
- **GPU 原生消费者（不下载）**：`autoware_ground_segmentation_cuda`（本车已编译，`use_cuda_ground_segmentation` 开关接 `/concatenated/pointcloud/cuda`，上游 [README](https://github.com/autowarefoundation/autoware_universe/blob/main/perception/autoware_ground_segmentation_cuda/README.md)）、`autoware_lidar_centerpoint`（[#9453](https://github.com/autowarefoundation/autoware_universe/pull/9453)，2025-03-30 起），以及后续 transfusion/ptv3 等。即：**若下游全是 GPU 消费者，整条传感-感知链无 D2H；CenterPoint 本身输出检测结果（CPU 侧消息）属感知出口，与该问题无关**。
- 相关 open bug：[#13546](https://github.com/autowarefoundation/autoware_universe/issues/13546) ground_segmentation_cuda 输出 PointCloud2 复用输入 row_step，下游 filter 拒收（2026-10-26，本车用该包时留意）。

---

## 7. 原始引入 PR 与实测数据（含 AGX Orin 问题）

### PR #9454（包引入）与 #10300（CUDA concat 引入）的 benchmark
[PR #9454 正文](https://github.com/autowarefoundation/autoware_universe/pull/9454)（#10300 同表转贴）——**测试平台是 RTX 4060 笔记本 + Intel Ultra 7 165H（22 核），不是 AGX Orin**；TIER IV taxi 数据 logging simulator 回放，链路到 CenterPoint 为止：

| 节点 / 处理耗时 [ms] | CPU 现状 | CUDA PR |
|---|---|---|
| crop_box_filter_self | 5.81 | N/A（融合） |
| crop_box_filter_mirror | 4.59 | N/A（融合） |
| distortion_corrector | 10.96 | N/A（融合） |
| ring_outlier_filter | 10.69 | N/A（融合） |
| cuda_pointcloud_preprocessor | N/A | **3.08（其中 2.03 是 H2D 拷贝）** |
| concatenate_data_synchronizer | **7.83** | **0.70** |
| 合计 | 38.8 | 3.78（"10.26 speedup"） |

### AGX Orin 相关实测
- **唯一找到的 Orin 实测记录**：open PR [#13301](https://github.com/autowarefoundation/autoware_universe/pull/13301)（2026-08-31）正文："**All pass on an AGX Orin (JetPack 6.2, CUDA 12.6, sm_87)**"——功能/单元测试通过，**无性能数字**（作者明言 "No benchmark against the CPU filters. The argument is capability, not throughput."）。与本车 JP6.2/sm_87 完全同构，是可编译可运行的强信号。
- **上游 PR/issue/blog 中查不到任何 AGX Orin CPU 占用对比数字**（#9454 全部 9 条评论 grep Orin/Jetson/AGX/aarch64 均无命中；"主打 Jetson" 的说法未在这些 PR 文本中出现——该说法的出处未能证实）。
- 间接数据：#13287 changelog 附带 **X2 平台（8 雷达，10Hz 回放）** 显存实测——修复前每帧分配 110.2MB 只为装 13.7MB 点云，进程级池 reserved 800MiB→416MiB、live 649MiB→328MiB（平台未注明是否 Orin）。

---

## 8. 0.51.0 → 0.53.x 的包内变更清单与直用/升级评估

### 8.1 语义/行为修复（0.51.0 已知缺陷）
1. **concat 输出缓冲 N 倍过分配**（0.51.0 源码可见：`max_concat_pointcloud_size_ * input_topics_.size()`）→ [#13287](https://github.com/autowarefoundation/autoware_universe/pull/13287)。本车 0.51.0 + cuda_blackboard 0.3.0（无池、同步 malloc/free）下，后果是**首次/变密帧的 cudaMalloc 延迟尖峰与瞬时显存峰值**（4 雷达=4 倍），非永久占用。
2. **TF 查询失败静默用单位阵**（0.51.0 combine handler L155-157）→ main 已改为**丢弃该源 + STATUS_INVALID 上报**（#12873 后的 [main 版本](https://github.com/autowarefoundation/autoware_universe/blob/main/sensing/autoware_cuda_pointcloud_preprocessor/src/cuda_concatenate_data/cuda_combine_cloud_handler.cpp)）。这是实车安全相关差异：0.51.0 上 TF 树短暂缺失时会把未变换的点当 base_link 系发布。
3. **CUDA 错误跨节点泄漏可整容器 abort**（空点云零尺寸 grid 未检查等）→ [#13157](https://github.com/autowarefoundation/autoware_universe/pull/13157)。
4. per-topic 同步回发云戳差异 → [#13318](https://github.com/autowarefoundation/autoware_universe/pull/13318)。
5. 每帧 thrust 运行时分配/无常驻缓冲（延迟抖动）→ [#13134](https://github.com/autowarefoundation/autoware_universe/pull/13134)/[#13135](https://github.com/autowarefoundation/autoware_universe/pull/13135)/[#13136](https://github.com/autowarefoundation/autoware_universe/pull/13136)、[#13412](https://github.com/autowarefoundation/autoware_universe/pull/13412)。

### 8.2 破坏性/依赖变更
- **#12872/#12873 重构**：`CudaPointCloud2Traits` 模板参数被移除（直接用 `cuda_blackboard::CudaPointCloud2`），`CombineCloudHandler` 构造签名去掉 node 引用、新增 matching_strategy 参数；`cuda_cloud_collector.cpp`/`cuda_collector_matching_strategy.cpp` 在 main 已删除（逻辑并入）。**只影响直接引用这些符号的外部代码**，launch/参数层面无破坏。
- **cuda_blackboard 0.3.0→0.4.0/0.5.0**：0.4.0 引入进程级异步内存池与 `user_stream` API（#12799 依赖它）；0.5.0 加 agnocast 兼容发布路径。行为变化：分配从"同步 malloc/free"变"池化异步"。
- 输出点类型仍固定 XYZIRC；可配置 XYZIRCT 在 open PR（#13323/#13324）。

### 8.3 cherry-pick 依赖链评估（不升级 0.51 整仓）
| 欲 pick 的修复 | 0.51.0 上的依赖 | 可行性 |
|---|---|---|
| #13287（去 N 倍过分配） | 纯包内两处分配语句，无新 API | ✅ 直接 cherry-pick/手工改 5 行 |
| #13318（oldest_stamp） | 一行赋值；0.51.0 对应位置（combine handler L265）存在 | ✅ 手工一行 |
| #13157（CUDA 状态检查） | 依赖 `autoware/cuda_utils/cuda_check_error.hpp`——0.51.0 的 universe 自带 `sensing/autoware_cuda_utils`，已满足；改动范围限本包 | ✅ 可 pick，文件数稍多 |
| #13134/#13135/#13136/#13412（性能栈） | 三者相互叠加（#13137 测试依赖栈内结构），量级接近 0.53 包级升级 | ⚠️ 不建议单 pick |
| #12799（stream 交给 blackboard） | **需要 cuda_blackboard ≥0.4.0** | ⚠️ 若 pick 须同时升 cuda_blackboard（独立包，编译依赖少，可单独升并回归） |

**建议路径**：0.51.0 上**直接启用已有 CUDA concat（无需等上游）**，最小修复集 = #13287 + #13318 + #13157（合计 ~几十行，全部包内自洽）；显存池与抖动收益（cuda_blackboard ≥0.4.0 + #12799 + #13134-36）可作为第二阶段，届时评估整包升 0.53 与否。

---

## 9. 维护状态

- **commit 活跃度**：`sensing/autoware_cuda_pointcloud_preprocessor` 路径自 2026-04-01 以来 **21 个 commit**，最新 **2026-11-04**（调查前 1 天，Yi-Hsiang Fang，concat core 继续重构）。主要贡献者：Max Schmeller（NVIDIA）、Yi-Hsiang Fang、KyoYamashita、Ryohsuke Mitsudome、Amadeusz Szymko（NVIDIA）、knzo25（原作者）。commit 列表见 [GitHub commits API](https://api.github.com/repos/autowarefoundation/autoware_universe/commits?path=sensing/autoware_cuda_pointcloud_preprocessor&since=2026-04-01T00:00:00Z)。
- **open PR（本包相关）4 个**：#13301（新算子）、#13323/#13324（XYZIRCT 输出）、#12874（Python 绑定），均有 2026-10/11 的更新活动。
- **open issue**：按包名全文搜索 universe，**0 个 open issue**；感知侧相关 open bug 仅 #13546（ground_segmentation_cuda row_step）。cuda_blackboard 仓库 open：1 个真 issue（[#12](https://github.com/autowarefoundation/cuda_blackboard/issues/12) volatile durability 限制，2025-06 至今）+ 杂务 PR。
- 判定：**活跃维护中**，且方向是持续扩张 GPU 消费者生态（ground_segmentation_cuda 0.50.0 起、centerpoint 2025-03 起、新模型接黑板）。

---

## 10. 来源清单（全部为调查当日可访问链接）

- 包与文档：[README@main](https://github.com/autowarefoundation/autoware_universe/blob/main/sensing/autoware_cuda_pointcloud_preprocessor/README.md) · [cuda-concatenate-data.md](https://github.com/autowarefoundation/autoware_universe/blob/main/sensing/autoware_cuda_pointcloud_preprocessor/docs/cuda-concatenate-data.md) · [cuda-pointcloud-preprocessor.md](https://github.com/autowarefoundation/autoware_universe/blob/main/sensing/autoware_cuda_pointcloud_preprocessor/docs/cuda-pointcloud-preprocessor.md) · [CHANGELOG.rst](https://github.com/autowarefoundation/autoware_universe/blob/main/sensing/autoware_cuda_pointcloud_preprocessor/CHANGELOG.rst)
- 版本钉扎：[build_depends_stable.repos@0.51.0](https://github.com/autowarefoundation/autoware_universe/blob/0.51.0/build_depends_stable.repos) · [@main](https://github.com/autowarefoundation/autoware_universe/blob/main/build_depends_stable.repos)
- PR/issue：#9454 · #9453 · #10298 · #10300 · #10566 · #10812 · #11122 · #11714 · #11766 · #11960 · #12059 · #12194 · #12493 · #12496 · #12799 · #12872 · #12873 · #13134 · #13135 · #13136 · #13157 · #13287 · #13318 · #13412 · #13301 · #13323 · #13324 · #12874 · #13546 · [autoware#7340](https://github.com/autowarefoundation/autoware/issues/7340)（均在 autowarefoundation/autoware_universe 或 autowarefoundation/autoware 下）
- cuda_blackboard：[README@main](https://github.com/autowarefoundation/cuda_blackboard/blob/main/README.md) · [releases](https://github.com/autowarefoundation/cuda_blackboard/releases) · [0.3.0 cuda_unique_ptr.hpp](https://github.com/autowarefoundation/cuda_blackboard/blob/0.3.0/include/cuda_blackboard/cuda_unique_ptr.hpp) · [0.3.0 cuda_blackboard_publisher.cpp](https://github.com/autowarefoundation/cuda_blackboard/blob/0.3.0/src/cuda_blackboard_publisher.cpp) · [main cuda_blackboard_publisher.cpp](https://github.com/autowarefoundation/cuda_blackboard/blob/main/src/cuda_blackboard_publisher.cpp) · [main cuda_blackboard.hpp](https://github.com/autowarefoundation/cuda_blackboard/blob/main/include/cuda_blackboard/cuda_blackboard.hpp) · [main cuda_mem_pool_context.cpp](https://github.com/autowarefoundation/cuda_blackboard/blob/main/src/cuda_mem_pool_context.cpp) · [issue #12](https://github.com/autowarefoundation/cuda_blackboard/issues/12)
- 源码（0.51.0 tag）：[cuda_concatenate_and_time_sync_node.cpp](https://github.com/autowarefoundation/autoware_universe/blob/0.51.0/sensing/autoware_cuda_pointcloud_preprocessor/src/cuda_concatenate_data/cuda_concatenate_and_time_sync_node.cpp) · [cuda_combine_cloud_handler.cpp](https://github.com/autowarefoundation/autoware_universe/blob/0.51.0/sensing/autoware_cuda_pointcloud_preprocessor/src/cuda_concatenate_data/cuda_combine_cloud_handler.cpp) · [launch](https://github.com/autowarefoundation/autoware_universe/blob/0.51.0/sensing/autoware_cuda_pointcloud_preprocessor/launch/cuda_concatenate_and_time_sync_node.launch.xml) · [CPU param yaml](https://github.com/autowarefoundation/autoware_universe/blob/0.51.0/sensing/autoware_pointcloud_preprocessor/config/concatenate_and_time_sync_node.param.yaml)
- 其他仓库：[autoware_cuda](https://github.com/autowarefoundation/autoware_cuda) · [autoware_cuda_utils CHANGELOG](https://github.com/autowarefoundation/autoware_cuda/blob/main/autoware_cuda_utils/CHANGELOG.rst) · [ground_segmentation_cuda README](https://github.com/autowarefoundation/autoware_universe/blob/main/perception/autoware_ground_segmentation_cuda/README.md) · [sample_sensor_kit_launch#111](https://github.com/autowarefoundation/sample_sensor_kit_launch/pull/111)

### 查不到 / 未能证实的事项（禁止编造声明）
1. AGX Orin 上的 CPU 占用/延迟官方 benchmark：**不存在**（仅 #13301 功能测试）。
2. "cuda_pointcloud_preprocessor 主打 Jetson AGX Orin"的具体出处：**未找到**（#9454 正文与评论均无 Jetson/Orin 字样）。
3. CUDA concat 在多雷达高级匹配（advanced + noise_window）模式下的实测丢帧率：上游无数据。
4. 本车实测的"concat 丢帧 4-10%"在上游 issue 中无对应报告（未检索到匹配 issue）。
