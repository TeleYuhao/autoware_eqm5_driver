# Jetson AGX Orin × Autoware 性能优化调查报告

**日期：** 2026-11-05
**调查方式：** 本机只读审计（源码/launch/构建/功耗/日志）+ 三路上游调研（证据文件×3，
见 §3 末路径）+ 既有实测（票 08/09 微基准、NVJPG 实验系列、agnocast e2e）
**约束遵守：** 全程只读；未装包、未改配置、未重编业务包；NVJPG 路线未重开
**证据分级：** 【实测】本机跑过 / 【官方】NVIDIA/Autoware/ROS 官方文档或论文 /
【上游】PR/issue/源码 / 【轶事】论坛/博客未验证 / 【推算】由实测外推

---

## 1. 执行摘要：当前最值得做的 5 项

| # | 事项 | 类型 | 收益 | 依据 |
|---|---|---|---|---|
| 1 | **修复 4 包 Release 缺失**——cuda_pointcloud_preprocessor/shape_estimation/detected_object_feature_remover/raindrop_cluster_filter 正以 -O0 跑生产（agnocast 回滚重编时漏 `--cmake-args Release`） | 构建修复 | 免费 CPU（幅度待测） | 【实测】467 包 Release vs 11 包空，名单精确吻合回滚集 |
| 2 | **TL 重复解码去重**（票 09 第一步，5→3 路） | config | -0.3~0.4 核 | 【实测】launch 层实锤重复 |
| 3 | **CycloneDDS 大消息三参数调优**（FragmentSize/WhcHigh/SocketReceiveBufferSize + presence_required） | config | 待 A/B；官方机制支持 | 【上游】0.10.5 默认 FragmentSize=1344B、WhcHigh=500kB 达线即挂起 writer（#559）；presence_required 即 eno1 坑官方对应项 |
| 4 | **intra 对症复测**——根因候选已从"谜"收窄为两个具体上游项 | 台架实验 | ~1 核（微基准 31× 差距） | 【实测+上游】rclcpp#2012（本机 16.0.19 在受害区间，修复未回 Humble）+ cuda_blackboard#12（本地老版适用性存疑） |
| 5 | **CUDA 传感链台架 POC**——本地 0.51 组件已齐（含 cuda concat + ground_segmentation_cuda），**无需全量升级** | 台架实验 | 未知（唯一官方数字出自 RTX 4060 笔记本，不可迁移） | 【上游】PR #10300（0.45.0 起）；维护活跃 |

已定案关闭（不再投入）：NVJPG 硬件解码、CUDA JPEG（nvImageCodec 在 Orin iGPU 无 CUDA-SM 路径，
见 §6）、SIM 第三方中间件、StreamPETR 切换（lidar 模式）。

---

## 2. 当前系统画像

### 2.1 硬件/系统
- Jetson AGX Orin 64GB / 12 核 / JP6.2 (R36.4.7) / TZTEK 内核 5.15.148-tegra
  （CONFIG_LOCKDEP=y、KPROBES=y，非实时）
- CUDA 12.2 + 12.6 工具链；cuInit 正常（NVJPG 实验期间验证）
- 功耗：MAXN ✅；**CPU governor = schedutil**（官方定位"省电优先"）；
  jetson_clocks 未启用（root 权限才可查状态）
- 【实测】tegrastats 首跑日志为空载样本（CPU 0-12%、GR3D 4-6%、RAM 6.5GB、
  GPU_SOC 6.8W）——**负载基线数据仍缺**

### 2.2 软件栈
- Autoware Universe 0.51.0（HEAD d4d260983 2026-05-03）+ autoware_core 1.8.0 +
  agnocast 2.3.3；ROS 2 Humble（**rclcpp 16.0.19** / rmw_cyclonedds 1.3.4 / rcl 5.3.13）
- EQM5 overlay：`/home/nvidia/autoware_eqm5`（sensor_kit_launch + vehicle_launch + 补丁版
  tier4 launch）；容器 autoware-eqm5（privileged、host 网络）
- 构建：467 包 Release / **11 包空（-O0）**（§1 第 1 项）

### 2.3 运行拓扑（静态核实）
- **单一大容器 `/pointcloud_container`**：传感 17 组件（4×[crop_self→crop_mirror→
  畸变校正→ring_outlier] + concatenate_data）+ 感知组件（CudaVoxelGridDownsampleFilter
  现役 + PickupBased CPU 备份 + ground_segmentation + OGM + detection/tracking/
  prediction + TL 链）；`camera_decompress_container`（5× ImageTransportDecompressor，
  MT 容器，intra=false）+ camera_info_fixer（补 TZTEK 零 P 矩阵）
- intra 现状：**传感侧 launch=false（10-22 断流注释在文件里），感知侧=true**——不一致
- concat 参数：advanced matching / 50ms 噪声窗；**逐雷达畸变校正=开**，concat 层
  运动补偿=关；`perception_mode=lidar`；TL 遮挡预测借用前雷达 raw_ex
- cyclonedds.xml：绑 lo+eno1、MaxMessageSize=64000B、**无 FragmentSize 调优**
- TL 检测器/分类器 **已 TensorRT FP16**（precision: fp16）；无 INT8

### 2.4 瓶颈清单（按已量化程度）
1. 传感链 DDS 搬运 ≈1 完整核【实测：微基准 34.2%核/83MB/s vs intra 1.1%核，31×】
2. **图像链 DDS ≈310MB/s（5 路×6.2MB×10Hz）从未归账**——订阅端序列化税散落在
   消费进程里，推算 1-2 核量级【推算】
3. concat 丢帧 4-10%、感知链慢性饥饿（CUDA 票据 0.4-1.3 条/s 无人消费）
   【实测；**已证实非泄漏**：0.3.0 源码 tickets=0 不注册不发布】
4. 相机解码 0.7-1 核（含 TL 重复解码 ~0.3-0.4 核）【实测】

---

## 3. 上游调查证据表

| 结论 | 来源/版本 | 分级 | 对本机适用性 |
|---|---|---|---|
| agnocast IPC 开销与消息大小无关；PointCloud 预处理平均/最坏响应时间 -16%/-25% | ISORC 2025 论文 arXiv:2506.16882（agnocast 官方） | 官方 | ✅ 直接支持票 08 路线 |
| rclcpp#2012：MT executor + MutuallyExclusive 丢 Waitable 句柄→回调不进；修复 #2109 只进 rolling，Humble ≤16.0.23 未回灌 | ros2/rclcpp | 上游 | ⚠️ 本机 16.0.19 在受害区间；**intra 复测首要嫌疑** |
| rclcpp#2164：队列灌满后 executor 不再服务 | 已入 Humble | 上游 | 次嫌疑 |
| cuda_blackboard#12：transient_local 与 intra 互斥 | cuda_blackboard 上游 | 上游 | ⚠️ **本地老版用默认 volatile**（源码已核），适用性存疑，复测需辨因 |
| CycloneDDS 0.10.5 默认 FragmentSize=1344B；WhcHigh=500kB 达线挂起 writer（#559 大消息发布阻塞回调组）；SocketReceiveBufferSize 仅请求 1MiB；`presence_required=true` 接口缺失拒启 | CycloneDDS 官方文档+rmw 1.3.4 | 上游 | ✅ 本机 rmw 1.3.4/0.10.5 代；eno1 坑的官方对应项即 presence_required |
| CUDA concat 存在：PR #10300（2025-04-22 合入，0.45.0 起），**0.51 已自带**；匹配策略/TF/运动补偿与 CPU 版等价，launch 复用同参数文件；输入仅收 GPU CudaPointCloud2；**输出固定 16B XYZIRC（ring/time 丢弃）** | autoware_universe PR #10300 | 上游 | ✅ 无需 backport |
| CUDA 链 0.51 已知缺陷修复：#13287（输出缓冲按雷达数 4 倍过分配）/ #13318（per-topic 戳）/ #13157（CUDA 错误可 abort 整容器；**TF 查不到时 0.51 静默用单位阵**） | autoware_universe PRs | 上游 | ⚠️ cherry-pick 项，全部包内小改 |
| CUDA 预处理器包维护活跃：7 个月 21 commits（最新 2026-11-04），4 个 open PR 扩算子 | autoware_universe | 上游 | ✅ |
| CUDA 预处理加速比 10.26×/concat 7.83→0.70ms | autoware_universe #9454 | 上游 | ❌ **出自 RTX 4060 笔记本，不可迁移**；AGX Orin 仅 #13301 功能级验证，无 Orin CPU 官方实测 |
| Isaac ROS AGX Orin：Rectify 1080p 1220fps/0.28ms；DNN Image Encoder 1200p 423fps/4.5ms | nvidia-isaac-ros 官方性能页 | 官方 | ✅ GPU 预处理在本平台有 10× 余量 |
| jetson_clocks=静态最大频率官方定义；MAXN≠最大性能（超 TDP 硬件节流）；performance governor 官方支持 | Jetson R36.4.3 Developer Guide | 官方 | ✅ |
| Orin INT8:FP16 峰值=2:1；DLA 仅 FP16/INT8、不支持 dynamic shape、Softmax 仅 Orin | TensorRT 官方层支持表 | 官方 | ✅ |
| CUDA nvJPEG 平台支持列表（12.6→13.5）无 Orin（dGPU + Jetson Thor）；论坛官方"not supported on Jetson"；nvimgcodec tegra wheel 无 nvjpeg extra | CUDA nvJPEG 文档 + PyPI 实物解包 | 官方+实测 | ❌ CUDA JPEG 在 Orin iGPU 不存在（定案） |
| 容器化提帧率轶事（相机驱动+订阅方同容器→25-26fps 恢复） | 论坛/博客 | 轶事 | 方向已采用；增量并入 intra 复测 |
| SIM 中间件（Orin 实测降尾延迟）；StreamPETR GPU 流水线 | 论文/上游包 | 论文/上游 | ❌ 与 agnocast 重叠 / lidar 模式不适用（见 §6） |

证据文件：`cuda-pointcloud-preprocessor-research.md`、
`nvimgcodec-cuda-jpeg-research.md`、`jetson-autoware-practices-research.md`
（同目录，均含逐条链接）

---

## 4. 优化候选方案对比矩阵

按 **收益确定性 × 工程成本 × 风险** 排序：

| ID | 方案 | 解决的瓶颈 | 机制 | 本机条件 | 预期收益 | 成本 | 安全风险 | 验证方法 | 回滚 | 建议 |
|---|---|---|---|---|---|---|---|---|---|---|
| R0 | Release 重编 4 包 | -O0 白烧的 CPU | 恢复 -O3/-O2 | ✅ 只差重编 | 待测（≥0 为正） | 重编 4 包 | 低（无 API 变化） | perf_probe + 进程 CPU 前后对照 | 重编记录可复现 | **立即**（授权后） |
| R1 | TL 去重 | 重复解码+重复发布 | 5→3 路 remap | ✅ 等接线确认 | -0.3~0.4 核【实测机制】 | config | 低（同名化后理论零差异） | TL 输出灯色一致性 + tegrastats | launch 改回 | **立即**（等确认） |
| R2 | CycloneDDS 三参数+presence_required | 大消息 writer 挂起/分片开销/eno1 拒启 | 放大 Fragment/WhcHigh/rmem；显式接口处理 | ✅ config 级 | 待 A/B【官方机制支持】 | config | 低-中（QoS 行为变化需回归） | 30min 回放对照（丢帧/延迟/CPU） | 恢复 xml | **台架 A/B** |
| R3 | 基线+归账测量 | （解锁一切 A/B） | perf_probe+tegrastats 负载+per-process CPU | ✅ 工具已就位 | — | 半天 | 无 | — | — | **立即** |
| R4 | intra 对症复测（含解压容器并入变体） | ~1 核 DDS 税 | 进程内零序列化 | ✅ 但有已知 bug 类 | ~1 核【实测微基准】 | launch 实验+vector 辨因 | 中（10-22 断流类故障；#2012 未修） | 30min 无断流+全链 Hz | launch arg 默认 false | **台架 POC** |
| R5 | jetson_clocks / performance governor | 频率爬坡抖动 | 锁频 | ✅ 但功耗墙未知 | 延迟抖动↓（非总 CPU↓） | 用户 sudo | 中（TZTEK 载板散热/功耗） | 循环延迟 p99 + 温度 | `jetson_clocks --restore` | **台架 A/B** |
| R6 | CUDA 传感链 POC | concat CPU + 传感链 H2D/拷贝 | 全链 GPU 化+GPU 拼接 | ✅ 组件齐（§5） | **未知**（无 Orin 数据） | 中高（接线+3 修复+字段核实） | 中（#13157 abort 类故障） | 分级 POC + 目标数一致性 | 独立 launch 变体，不动生产 | **台架 POC** |
| R7 | R2A 桥受控复测 | （为 0.53 铺路；本身无零拷贝） | 桥中继 DDS→agnocast | ✅ 基础设施就绪 | 桥有序列化，收益=0，价值=验证 | 单点重编 | 中（同内核 #947 panic 红旗） | `ros2 topic list_agnocast` bridged 标记 | 回滚 4 包 | **台架 POC** |
| — | CUDA JPEG / NVJPG | — | — | 已定案不存在/负收益 | — | — | — | — | — | **放弃** |
| — | SIM 中间件 / StreamPETR / V4L2 重写 / agnocast 0.53 立即升级 | — | — | 前提不满足或触发条件未到 | — | — | — | — | — | **放弃/挂起** |

---

## 5. CUDA 点云预处理专项结论

**核心判断：值得台架 POC，不值得全量升级。** 本地 0.51 已具备全链组件，
升级不是前置条件。

**组件齐全性（本机源码核实）：**
- `cuda_pointcloud_preprocessor` 全节点 = organize + **crop_box 数组** + **3D 畸变
  校正** + **ring outlier filter**（参数 yaml 逐项核实）——与现链每雷达 4 个 CPU
  节点 1:1 对应
- `cuda_concatenate_and_time_sync`（PR #10300）：匹配策略/TF（managed_tf_buffer +
  GPU 逐点变换）/运动补偿与 CPU concat 等价，launch **复用同一参数文件**
- 下游 `autoware_ground_segmentation_cuda` **已编译安装**，eqm5 patched launch 已有
  `use_cuda_ground_segmentation` 开关（默认 false，`/cuda` 输入已接线）

**POC 链路设计：** 每雷达 raw_ex → `cuda_pointcloud_preprocessor`（内部 H2D，
GPU 出）→ `cuda_concatenate_and_time_sync`（GPU 匹配+拼接，须与前者**同容器**）
→ CudaPointCloud2 + ConcatenatedPointCloudInfo → ground_segmentation_cuda → 下游。
4 个 CPU 节点×4 雷达 + CPU concat（17 组件）→ 4+1 个 GPU 节点。

**必须先做的事（POC 前置）：**
1. **ring/time 字段依赖核实**——cuda concat 输出固定 XYZIRC 16B，ring/time 丢弃；
   本车 Vanjee 驱动输出 XYZIRCAEDT，下游 euclidean_cluster/ground_segmentation
   是否消费 ring 必须先查
2. cherry-pick 三修复：#13287（4 倍过分配，64GB 上也先省着）、#13318（per-topic 戳，
   直接关系我们 50ms 噪声窗场景）、#13157（容器 abort 防护）
3. **TF 防护**：0.51 在 TF 查不到时静默用单位阵——实车不可接受，POC 代码必须显式报错

**收益预期：** 未知。唯一官方数字 10.26× 出自 RTX 4060【上游】，Orin 无 CPU 实测；
且本车雷达负载（190×340×双回波×4 台@10Hz）与上游测试条件不同。POC 用
`eqm5_perf_probe.py` + per-process CPU time 实测说话。

---

## 6. 相机与视觉链专项结论

**CUDA JPEG：定案不存在，放弃。** nvImageCodec 的 CUDA-SM 内核（HYBRID/
GPU_HYBRID）运行前提是 CUDA 版 libnvjpeg——Orin 所有渠道均无（tegra wheel
0.10.0.9 实物解包无 nvjpeg extra；PyPI 无 nvidia-nvjpeg-tegra-cu12；nvJPEG 支持列表
无 Orin；NVIDIA 论坛官方确认）。nvimgcodec 在本机必然回退 libjpeg-turbo CPU
（与现状同源，零收益），其硬件分支=已关闭的 NVJPG。可选 30 分钟 venv 强装 POC
仅为永久封死议题，无预期收益。（证据：nvimgcodec-cuda-jpeg-research.md，13 项来源）

**可执行项：**
1. TL 去重（R1，等接线确认）——唯一 config 级正收益
2. **图像链 DDS 归账测量**（并入 R3）：310MB/s 推算 1-2 核，是全系统最大未测项
3. SDK 编码成本测量：ros2_demo 链接 libjpegenc/libnvjpeg（已实证），编码侧 CPU
   从未量过（并入 R3）

**GPU 预处理（P2）：** Isaac ROS 官方数字证明 Orin 上 GPU 化 Rectify/Resize 有
10× 余量；本车现状是"当作已矫正"的近似 + camera_info_fixer 补丁，接入真实矫正
节点时应选 GPU 版。非当前瓶颈，挂起。

**TensorRT（现状良好，P2 研究项）：** TL 链已 FP16。INT8 需标定数据集（无现成），
DLA 受算子限制（无 dynamic shape）——预期收益有限，维持 FP16 即可。

**社区材料评估**（用户提供的 GMSL 多相机优化方向，已分级并入 §3）：
V4L2/DMA 采集/虚拟通道三项前提是 TZTEK 私有 SDK 不满足的，归 vendor 长期项；
容器化已采用；SIM/StreamPETR 放弃理由见 §4。

---

## 7. ROS 2 / Agnocast / DDS 优化结论

**DDS（cyclonedds 1.3.4 / 0.10.5）：** 默认 FragmentSize=1344B——5.7MB 消息切
~4300 分片；WhcHigh=500kB 达线即挂起 writer（#559：**大消息发布阻塞整个回调
组**——这可能解释部分 concat 丢帧！）；rmem 默认仅请求 1MiB。三项放大 +
presence_required 显式化（顺带修 eno1 坑）→ R2，config 级，台架 A/B。

**intra-process：** 微基准 31× 差距（2.07MB@40Hz：34.2%核 vs 1.1%核）【实测】。
10-22 断流根因收窄为两个候选：① rclcpp#2012——本机 16.0.19 在受害区间且 Humble
无修复；② cuda_blackboard#12——但本地老版 QoS 为默认 volatile，适用性存疑。
复测设计必须能**区分两因**（变体：rclcpp 升到 16.0.23 仍复现→非 #12 的版本因素；
换 executor/callback-group 组合→辨 #2012）。

**agnocast：** 基础设施全就绪（票 08）；官方 ISORC 论文数字支持路线本身；
bridge 在 2.3.3 存在（已修正归因）；R2A 桥受控复测在列（R7）；0.53 升级挂起
（触发条件：上游 concatenate_data wrapper PR 合入——届时 cherry-pick 单 PR 优于
全量追版；agnocast 2.4 kmod 还需重走 TZTEK 双对齐 DKMS）。安全红旗 #947
（同内核 panic 报告）持续跟踪，上车启用前必须有台架长跑记录。

**系统层：** schedutil→performance / jetson_clocks 为 R5 A/B；官方明确 MAXN≠最大
性能；TZTEK 载板散热下功耗墙未知，先台架后决定是否上车。

---

## 8. 分阶段实施路线

### P0（授权后即可执行，全部低风险）
| ID | 依赖 | 命令/动作 | 指标 | 回滚 |
|---|---|---|---|---|
| R3 | 无 | 台架 30min 回放：`eqm5_perf_probe.py 1800` + `tegrastats --interval 1000` + 全进程 `/proc/<pid>/stat` CPU 归账 | 基线文件入库 sensor_logs/ | 只读 |
| R0 | R3（有基线才能验收益） | 容器内 `colcon build --packages-select autoware_cuda_pointcloud_preprocessor autoware_shape_estimation autoware_detected_object_feature_remover autoware_raindrop_cluster_filter --cmake-args -DCMAKE_BUILD_TYPE=Release`（沿用 AGENTS.md 容器构建规则+PIPESTATUS 门禁） | CMakeCache=Release + perf_probe 对照 + 无功能回归 | 重编记录可复现（旧 build 目录留存） |
| R1 | 接线确认 | 票 09 第一步 remap + wrapper 默认值冲突一并修 | TL 灯色一致性 + 解压 CPU -0.3~0.4 核 | launch 改回 |

### P1（台架 A/B，逐项独立回滚）
| ID | 依赖 | 动作 | 指标 | 回滚 |
|---|---|---|---|---|
| R2 | R3 | cyclonedds.xml 三参数 A/B（建议值按 jetson-autoware-practices-research.md §3） | 丢帧率/发布延迟 p50-p99/CPU | 恢复 xml |
| R4 | R2 | intra 对症复测：辨因变体 + 解压容器并入 pointcloud_container 变体 | 全链 Hz 30min 无断流 | launch arg 默认 false |
| R5 | R3 | jetson_clocks A/B（sudo） | 循环延迟 p99/温度/功耗 | `jetson_clocks --restore` |
| R6 | R0（先修 -O0） | CUDA 传感链分级 POC（独立 launch 变体） | concat 丢帧率/感知 CPU/目标数一致 | 不动生产 overlay |
| R7 | 无 | R2A 桥复测（票 08 调研节流程） | bridged 标记 + 链路无断粮 | 4 包回滚流程已验证 |

### P2（触发条件制）
- agnocast 0.53 升级：等上游 concat wrapper PR
- GPU rectify：接入真实矫正节点时选 GPU 版
- INT8/DLA：有标定数据集后评估
- vendor 项：V4L2/NvBufSurface 栈、NVJPG 用户态接口、hazard bit12

---

## 9. 尚待验证的技术问题（推测与事实的边界）

1. **CUDA 链在 Orin 的真实 CPU 收益**——无官方数据，POC 是唯一途径
2. **intra 断流根因**——#2012 与 cuda_blackboard#12 的相对贡献未辨
3. **图像链 310MB/s 的真实 CPU 成本**——推算值，R3 归账后成实测
4. **Release 修复的实际降幅**——cuda 预处理器宿主侧编排 -O0 的影响未知
5. **ring/time 字段依赖**——下游是否消费未查，CUDA 链 POC 的硬前置
6. **cuda_blackboard CUDA IPC 在 TZTEK 内核的可用性**——cuInit 正常是好信号，
   跨进程 IPC handle 未验
7. **jetson_clocks 的功耗/温度墙**——TZTEK 载板散热能力未知
8. **TZTEK 内核 rmem 上限**——`net.core.rmem_max` 实际可调值决定 CycloneDDS
   缓冲上限
9. **SDK 编码 CPU 成本**——从未测量

---

## 10. 最终推荐：下一步 3 个台架实验

**E1 基线+归账测量（解锁一切 A/B，半天，零风险）**
回放同一 bag 30min：perf_probe 全链 Hz/延迟 + tegrastats + 全进程 CPU 归账
（重点：图像链各消费者进程单独记账）。产出=后续所有实验的对照基线。

**E2 config 双项 A/B（一轮台架测两个独立项，各自可回滚）**
① Release 重编 4 包前后对照；② cyclonedds.xml 三参数前后对照。
指标：全链 Hz、丢帧率、发布延迟 p50/p95/p99、总 CPU 核数、关键进程 CPU time。
验收：任一项若 CPU 不降或延迟升/正确性破，如实停止该项。

**E3 intra 对症复测（1 天台架）**
在 E1 基线上：变体 A（rclcpp 16.0.23 + 现 launch）、变体 B（辨 executor/callback
group 因素）、变体 C（解压容器并入 pointcloud_container）。每变体 30min 无断流
才算通过；失败即回 false，结论回写票 08。

---

## 11. 性能验收标准（所有实验遵守）

- 输入条件可比较：同一 bag、同一时长、同一 nvpmodel/时钟状态、容器与启动参数记录在案
- 必须记录：总 CPU 核数与各关键进程 CPU time、GPU 利用率/显存/频率、相机与
  雷达实际输入输出 Hz、端到端 p50/p95/p99、丢帧/断流/队列积压、图像点云
  时间戳/TF/下游功能正确性（目标数一致性、TL 灯色）
- 所有改动涉及版本、配置、编译参数写入实验记录
- **不得只凭 FPS 或 tegrastats GPU 百分比宣称优化成功**
- 新路线止损条件：省 CPU 不明显 / 延迟增加 / 正确性破坏 / 引入高风险依赖——
  如实提出停止建议并回写票据
