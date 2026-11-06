# E1 v8 结果 + 雷达链回放断流根因（2026-11-06 凌晨）

**v8（清场后干净机 + voxel 0.1）对照：**

| 指标 | v6(污染+0.05) | v7(污染+0.1) | **v8(干净+0.1)** |
|---|---|---|---|
| camera_01 rect_color | 1.80Hz | 0.49Hz | **5.66Hz**（输入的 91%） |
| tracking/objects | 3.03Hz | 0.67Hz | **6.59Hz** |
| 播放中段 CPU 12 核 | 95.0% | 97.8% | **81.0%** |
| RAM | 16.4GB | 20.9GB | **13.6GB** |
| 雷达 concatenated | 0 | 0 | **仍为 0** |

**去污染 = 相机链 91% 吞吐 + CPU -14 点 + RAM -3GB**——孤儿栈是此前
饥饿与假饱和的主犯。

## 雷达链回放断流：已隔离为两个叠加的具体缺陷

1. **畸变校正器加载即崩（实证）**：受控直启
   `pointcloud_preprocessor.launch.py` → 4 个
   `distortion_corrector_node` 全部 constructor 异常：
   `Statically typed parameter 'timestamp_mismatch_fraction_threshold'
   must be initialized`——生效参数文件
   `common_sensor_launch/config/distortion_corrector_node.param.yaml`
   缺该参数（install 版实测内容无此项）。**修复 = 参数文件补
   timestamp_mismatch_fraction_threshold: 0.01**（cuda 同名参数既有
   0.01 先例）。注意：校正器加载成功后回放仍需
   twist_with_covariance（vehicle_velocity_converter 依赖
   /vehicle/status，回放缺失 → 或需 use_distortion_correction:=false，
   lidar.launch.xml 默认即 false）

2. **全栈模式传感链发射不全（待查）**：v8 全栈只加载了 3 个传感节点
   （front crop_self/crop_mirror + concat），受控直启同文件发出 13 个
   （四路 crop×2/ring + concat）。全栈经
   tier4_sensing_component → sensor_kit sensing.launch.xml →
   lidar.launch.xml → pointcloud_preprocessor.launch.py 的 include
   链，与直启的参数流差异待查（疑 lidar.launch.xml 旧参数门控）。
   **这直接解释回放雷达链零输出**——rear/left/right 无链，
   concat 四路输入凑不齐。

## 污染事件记录（2026-11-06 凌晨）

E1 脚本清理不完整（漏独立节点）→ v5/v6/v7 三代孤儿栈累积
（~140 进程点名清杀），v7 的 A/B 结论因污染作废。脚本清理已
改为全覆盖 kill 列表 + foxglove 桥自恢复。

## 下一步（明日晨）

- [ ] 补畸变参数 → 受控直启复验 4 校正器加载成功
- [ ] 排查全栈传感链发射不全（lidar.launch.xml 参数门控）
- [ ] v9 干净回放：雷达链 0→? 为票 10 DDS A/B 与 voxel 0.1 的
      可信对照点
- [ ] 上车批照旧（真车 tegrastats 裁决饱和度）

## 2026-11-06 00:58 v9 补充（干净机+参数修复后）

- 直启 lidar.launch.xml（launch_driver:=false）：**13 传感节点全部加载 ✓**
  （四路 crop×2/ring + concat，distortion 按链路参数 false 不发射）
- 直启 pointcloud_preprocessor.launch.py：**17 节点全载（含修复后的
  4 个畸变校正器 ✓✓ 参数修复生效）**
- **但 v9 全栈仍只发射 3 个传感节点**（front crop×2 + concat）——
  与直启形成稳定复现的差异，v5→v9 五轮一致
- v9 期间直测：raw_ex 6.72Hz、self_cropped/mirror_cropped 有流
  （front 裁剪链活着）→ 断点在 ring_outlier 之后的 before_sync
  （rear/left/right 无链 + front 无 ring → concat 永远凑不齐）
- v9 probe 终值修正（此前读的是运行中未刷新表）：相机 rect_color
  4.18Hz / image_raw 3.92Hz / tracking 5.64Hz——相机链活但比 v8
  (5.66Hz) 低 ~25%，与回放慢于实时互相纠缠；"probe 全零"系中途
  误读，撤销该项待查
- **结论：3/13 发射异常是雷达链断流总根因，隔离在
  tier4_sensing_component → sensing.launch.xml → lidar.launch.xml
  → pointcloud_preprocessor.launch.py 的 include/参数流里；
  直启等价物已验证可载满 13 节点。晨间任务：沿 include 链逐级
  二分（先直启 sensing.launch.xml，再 tier4_sensing_component），
  修复后 v9b 重测**

## 2026-11-06 03:15 L1 分层回放（按消息计费第一份实证）

**配置**：仅传感链 13 节点直启（lidar.launch.xml, distortion off）+
同 bag 墙钟播放 + perf_probe 600s + 容器 ticks 采样。产物
`sensor_logs/l1_voxel01_20261106_031541/`。

| 指标 | L1 实测 | 对照 |
|---|---|---|
| 传感节点加载 | **13/13 ✓** | 全栈模式 0-3 |
| concatenated/pointcloud 峰值 | **10.2Hz**（=输入率，零丢失） | 全栈恒 0 |
| concatenated 600s 总量 | 3209 条（5.35Hz 均值，偶发秒级停顿：cyclic 峰值 6.9s） | — |
| **传感链整链 CPU** | **0.47 核**（container ticks 30390/644s，处理 4 路雷达输入 ~25.8k 云 + 3.2k 输出） | 全栈估 1 核（污染+并发） |
| 每输入云消息计费 | **~11.8ms CPU/条**（四路合计） | 首次有数 |
| 机器总体 | 12 核仍 86-100%（bag player + 内核态 DDS + 未归账） | 待 /proc/stat 分列 |

**结论**：①雷达链完全健康，L1 = 可信测量台；②整链 0.47 核远低于此前
全栈估计——**传感链不是 CPU 大户，大户在全栈的其余部分**（本地化/
规划/system 空转 + 内核态序列化）——与"裁剪栈后 0.096×实时仍 100% CPU"
互相印证，进一步坐实"减总负载要看非传感分支"；③concat 偶发 2.7s
processing 停顿是新观察项（allocator？四云对齐瞬时负载？），入票 12 POC
观察清单。

**票 12 CUDA POC 启动**：三 patch 已应用至 universe 源树（13157/13287/
13318 顺序叠加，git apply 干净），Release 重建进行中。

## 2026-11-06 04:35-05:10 L1 定版对照（干净机 × 2：CPU 链 vs CUDA 链，同 bag 同方法）

TF 根因修复后（L1 脚本加 robot_state_publisher 块），两链先后实测：

| 指标 | CPU 链（13 节点） | CUDA 链（5 节点+TF） |
|---|---|---|
| bag 播放 | 597s 实时 | 597s 实时 |
| 拼接输出 | **7.18Hz**（4307 条） | **8.56Hz**（output_info 85 帧窗，匹配率 93%） |
| 容器 CPU | **0.945 核**（采样器修正后真值） | **0.247 核** |
| GR3D GPU | ~2% | **17.6%** |
| 全机 CPU | 16.6%（~2 核） | **9.7%（~1.2 核）** |
| 节点异常 | 0 | 0 |
| processing 停顿 | 8.23ms 均值（2.7s 怪兽消失=污染时代产物） | 未测(下轮) |

**每输入云消息计费：CPU ≈25.7 core-ms/条 vs CUDA ≈6.7 core-ms/条 = 3.8× 降耗实证。**

- CUDA output_info 实测: 4 路 source 全部 frame_id=base_link + status=0(OK)
  ——GPU 拼接端到端功能正确
- 采样器已修正(精确 exec 路径匹配); 此前 0.47 核为错误 PID 空值, 0.945
  才是 CPU 链真值; L1-CUDA 首跑 0.146 核为无 TF 空转, 均作废
- **TF 根因通用**: CPU 链与 CUDA 链的回放都需要 TF 提供方, 两个脚本
  已内置 robot_state_publisher 块
- 资产: /home/nvidia/cuda_poc/(launch.py+param.yaml) +
  cuda_poc_patches/(三 patch) + l1_cuda_replay.sh(计费回放脚本)

## 结论（票 12 POC 验收）

CUDA 传感链在干净受控环境: **CPU 降耗 3.8×、GPU 利用 5.7%→17.6%、
吞吐不低于 CPU 链、零异常**——GPU 迁移的可行性获得第一份完整实证。
POC 收尾残留: ①输出点数与 CPU 链逐字节对照(语义等价性); ②L2 层
(加感知下游)验证 cuda_blackboard 消费; ③上车形态评估(全栈并发竞争
环境下的表现, 参考全栈发射异常票)。

## 2026-11-06 06:17-06:40 voxel 0.1/0.05 L2-lite A/B（方法论边界记录）

| 指标 | voxel 0.1 | voxel 0.05 | L1 基线(无voxel) |
|---|---|---|---|
| bag 播放 | 596s 实时 | 586s 实时 | 597s 实时 |
| 容器 CPU(13节点+voxel) | 1.107 核 | 0.985 核 | 0.906 核 |
| concat cyclic 峰值 | 4316ms | — | 148ms |

**判定: L2-lite 粒度无法分辨 voxel 尺寸的 CPU 差异**——0.1 增量(+0.20)
反而高于 0.05(+0.08), 与点数预期相反; 两组均有秒级停顿, 容器计费粒度
被运行间方差淹没。voxel 0.1 的真实收益(输出点数↓8× → 下游减负)需要
完整下游在环才能计量 → **验证主战场 = 今日上车批 + 真车对比**。
台架 voxel A/B 到此为止(方法学已文档化)。

## 2026-11-06 07:36 干净 L1 归账（/proc/stat 全列采样, 修正采样器后）

链路活跃窗口 856s（13 节点 + voxel 0.1 + bag 实时）：

| 去处 | 占用 |
|---|---|
| 容器（13 链 + voxel 0.1） | 0.66 核 |
| system（内核） | 0.66 核 |
| 其余（user+player） | 0.11 核 |
| **全机 busy** | **1.43 核（11.9%）**，idle 87.7% |

**结论修正（重要）**：干净环境下传感链+回放仅 **1.4 核**——"12 核墙"
不存在于传感链。此前 95-100% 饱和观测（v9c 全裁剪栈/污染轮）源于
**完整感知栈（TL 推理/OGMap/规划）+ 发射异常半栈 + 孤儿污染**的叠加，
与传感链无关。优化火力重定向：①票 15（发射异常）升优先——排障绊脚石；
②全栈减负（TL 节流等）主战场确认；③CUDA 链 0.7 核增量在干净环境
变小、全栈态才显全价值。

## 2026-11-06 09:05 干净 L1 归账定版（修正采样器复跑 085451, awk 精确列）

复跑动因：上节 07:36 记录的 /proc/stat 列存在错位（read 从 "cpu" 字面量
起读，user 槽被占）。本节为**列对齐后的权威数字**。13/13 节点 ✓，
bag 窗口 597s（120 样本），证据目录
`sensor_logs/l1_voxel01_20261106_085451/`。

**机器级分解（12 核，bag 窗口精确 Δ）：**

| 去处 | 占用 | 核数 |
|---|---|---|
| user | 8.3% | 1.00 |
| system（内核） | 7.8% | 0.93 |
| iowait | 1.0% | 0.12 |
| softirq | 0.6% | 0.07 |
| other（nice+irq） | 1.0% | 0.12 |
| **busy 合计** | **18.7%** | **2.24** |
| idle | 81.3% | 9.76 |

- **内核侧（system+softirq+iowait）= 1.12 核 = busy 的 50%**——传感链
  负载一半在内核（DDS 收发/网络栈/内存拷贝），用户态 profiling 不可见，
  这是 DDS 三参数（票 10）有效的直接佐证
- tegrastats 交叉验证 ✓：CPU avg 17.4%（≈18.7% 窗口差异内一致）、
  GR3D avg 6.1%（CPU 链 GPU 近空闲）、RAM 峰值 8198MB、**SWAP 峰值
  3051MB**（L1 也有换页——全栈态更甚，资源占用目标注意项）、tj 48.6°C
- 容器链计费沿用 0.945 核（031541，exec 路径精确匹配法，不受本次缺陷影响）
- concat 6.81Hz（perf_probe 600s 窗口，vs 门控实测 7.45Hz 同量级）

**新缺陷（采样器 cont/bag ticks 列无效）**：`pgrep -f` 模式命中采样器
自身 bash（脚本文本含两串），123 样本 cont==bag 恒等即铁证；bag 侧
"rosbag2_player" 模式根本不匹配 `ros2 bag play` 进程名。修复：pgrep 后
接 `grep -vw $$` 排自身 + bag 模式改 "ros2 bag play"。已在
`/home/nvidia/l1_sensing_replay.sh` 修正（路径 B 回归复用）。

**对结论的影响**：上节"1.4 核"修正为 **2.24 核 busy（其中链路容器
0.945 + bag/probe/TF ~0.3 + 内核 1.1）**——量级不变（idle 仍 81%），
"12 核墙不存在于传感链"结论维持；新增的 50% 内核占比是本节的
增量发现。
