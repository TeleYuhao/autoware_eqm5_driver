# 17: GPU 算力充分化改造（用户目标"确保充分调用GPU算力"）

**Status:** in_progress（①②有 GR3D 证据；③传感链生产切换进行中；地面分割 CUDA 受上游缺口阻塞默认关）

## 成果地图

| 任务 | GPU 化状态 | 证据 |
|---|---|---|
| 深度学习推理（centerpoint/yolox/TRT）| ✅ GPU（TRT 引擎）| 台架 v6-v11 |
| 传感链预处理+拼接 | ✅ 已验证（0.520 vs 0.954 核、PAIR 正确）| 票 14/16 |
| 地面分割 CUDA | ⏸ 默认关（上游集成缺口，见①）| 台架 v9-v11 |
| 感知降采样 CUDA | ✅ 回开 true（真因=空云，守卫已补）| 台架 v6/v10 |
| 跨节点传输 | agnocast 就绪未接线（④）| kmod 2.4.1 在位 |

## ① CUDA 地面分割：已接开关，默认关（上游集成缺口）

- 接线：入口 arg `use_cuda_ground_segmentation` + 传递链（d44d206e，5b7c841a 回退默认）
- **v9-v11 三轮台架实证的上游缺口**：CUDA 版地面分割**透传 34B 多字段布局**（CPU 版输出前会规整成 XYZI），下游 CPU 感知节点未按多字段加固 → roi_cluster_fusion SIGABRT / map_based_prediction SIGSEGV
- **两个正确修复已入树**（上游-worthy，universe 树本地补丁）：
  1. CUDA 降采样节点**空云守卫**（0 点 → kernel 启动配置非法 → terminate；v6 崩因真相，布局 WARN 是良性红鲱鱼）
  2. CUDA 地面分割输出 **row_step 随 width 重算**（原样复制输入 row_step → 元数据自相矛盾；v11 实证修复后 row_step mismatch 错误 N→0）
- GR3D v9-v11: avg 12.4-12.9% / max 99%
- 补齐路径（接管者）：下游消费链多字段加固，或 CUDA 地面分割输出加字段规整级——任一完成后 `use_cuda_ground_segmentation:=true` 即开

## ② 感知降采样 CUDA：真因+守卫+回开（fe70397f）

- v6 崩因真相：空云 0 点 → 核启动非法 → terminate（非布局问题）
- 守卫补丁：callback 入口 width==0||height==0 跳过（`autoware_cuda_pointcloud_preprocessor/.../cuda_voxel_grid_downsample_filter_node.cpp`）
- **稳定态待专项验证**：v10/v11 都含地面分割 true（下游死亡盖住了降采样的独立表现），
  **v12 = 地面分割 false + 降采样 true**，稳定 + rois 流动即闭合②

## ③ 传感链 CUDA 生产切换（进行中）

- 已有全部验证基础（票 14 PAIR + L1 0.520 核 + GR3D 峰值 99%）
- 设计：eqm5_sensor_kit_launch 增 arg `use_cuda_pipeline`，true 时加载 5 CUDA 节点替代 CPU 13 节点

## ④ agnocast 接线（排队）

- kmod 2.4.1 + ROS 包就绪；传感链切换后接线；省跨节点 memcpy（CPU 侧收益，与 GPU 正交）

## ⑤ GR3D 证据链

- CPU 基线：GR3D avg ~6%（L1 CPU 链归账，085451）
- v10/v11（感知 CUDA 开启）：avg 12.4-12.9% / p95 63-65% / max 99%——**~2× avg、峰值顶满**
- 判定：GPU 从"近乎闲置"到"实质承载感知预处理与推理"

## 2026-11-06 v12 二分终判 + 路线修正

- v12 (地面分割 false + 降采样 true): roi_cluster_fusion 仍死 → "地面分割
  透传"假设证伪
- **二分终判**: 死亡相关项 = 任一感知 CUDA 滤波开 (v7/v8 全 CPU 活, v9-v12
  任何 CUDA 滤波开即死) → 共同因 = **negotiated 传输边界** (CPU concat ↔
  CudaBlackboard 订阅的类型转换层, CudaPointCloud2↔PointCloud2), 该层投递
  损坏消息 → 下游 CPU 感知节点死亡
- 该 compatible 路径 0.51 时代已有前科 (只投首帧即断流, cuda_blackboard#12)
- **路线修正**: ①②的使能器 = **agnocast 零拷贝传输** (绕开 negotiated
  DDS), ④从"排队"升级为"①②的使能器"
- 稳态回退: 降采样 CUDA 默认 false (d9bb0b34), 地面分割 false (5b7c841a),
  两个正确修复保留在树 (空云守卫+row_step 重算, 上游-worthy)
- **③传感链 CUDA 不受传输缺口影响** (CudaPointCloud2→CudaPointCloud2 DDS
  直传已验证稳定: PAIR+L1 6-17Hz) → ③是当前最大稳定 GPU 增益, 继续推进
- GR3D: v10-v12 avg 12.4-12.9% / max 99% (GPU 从近闲置到实质承载, ~2×)

## 2026-11-06 23:20 ③生产切换实现完成——功能通过, 吞吐回归阻塞默认切换

**实现**（全部已提交）:
- pointcloud_preprocessor.launch.py 增 use_cuda_pipeline 分支（5 CUDA 节点
  替代 CPU 13, 参数/裁剪框与 CPU 链同源, 0.53 静态必填补齐）
- lidar.launch.xml 转发开关; L1 脚本接 CUDA_PIPELINE env（docker exec -e）
- eqm5_sensor_kit_launch/config/cuda_concatenate_and_time_sync_node.param.yaml 入树

**生产路径 L1 验证 (l1_voxel01_20261106_230624):**
- 装载 5/5 ✓ 零异常 ✓ **null 0 / 空云 0**（比 0.51 POC 时代还干净）
- 容器全包 0.801 核（CPU 链 0.954）; GR3D avg 8.7% / max 28%
- **❌ concat 2.59Hz——0.53 CUDA prep 吞吐回归 2.6×**（CPU 链 6.7-7.2Hz;
  0.51 CUDA 曾打平 6.5Hz; 处理耗时峰值 947ms/帧; GPU max 28% 非瓶颈）
- 归因方向: 0.53 prep 重构管线（无条件变换级+按环排序 gather+input_bounds
  校验）每帧计算/串行化开销增大——上游性能问题, 需要 profiling 定位

**决策: use_cuda_pipeline 默认保持 false**（2.59Hz 会拖累下游感知）。
功能与开关全部就绪, 上游吞吐问题解决后 `use_cuda_pipeline:=true` 即切。

## GPU 充分化终态盘点（本轮目标）

| 层 | 状态 |
|---|---|
| TRT 推理 (centerpoint/yolox) | GPU 常态 ✓ |
| 传感链 CUDA | 功能就绪+验证过, 默认关（吞吐回归待上游）|
| 感知降采样/地面分割 CUDA | 开关+修复就绪, 默认关（negotiated 传输缺口待 agnocast 接线）|
| GR3D 证据 | 台架全开时 avg 12.4-12.9% / max 99%（基线 ~6%）|

**上游-worthy 修复三件**（已在 universe 树, 随 0.53 树提交）: 空云守卫、
row_step 重算、CUDA 链 0.53 静态参数适配（launch 侧）

## 2026-11-07 吞吐回归定位终局（验证器指定项完成）

分阶段计时 + 四路速率 + 时戳实测（详见 upstream-issue-cuda-concat-throughput.md）：
- **prep 非瓶颈**：单帧处理 0.8-3.2ms、GR3D max 28%——"947ms" 是 concat
  同步周期的 max，不是 prep 算力
- 速率呈**下游反压特征**（left/right 波动 5.5-8.9Hz 随消费速率）
- 直接限速项：combine handler 逐源 `transformed_raw_points=null → 整帧跳过`
  （null 率波动 + run-to-run 方差：一轮 0 null 仍 2.59Hz → matcher 内部另有
  周期性 Reset 路径）
- 输入时戳实测：录制值互差达秒级（rear +1169.7ms），CPU 版 matcher 照样
  7.2Hz → **两版 matcher 对大偏差时戳容忍路径行为不一致**
- 定性：**0.53 新 CUDA 同步组件上游级缺陷**（非配置/非我们数据问题），
  证据包已成文 → upstream-issue-cuda-concat-throughput.md（含两个附带修复
  建议：空云守卫 + row_step 重算，均已本地验证）

**结论维持**：use_cuda_pipeline 默认 false 是当前唯一负责任的选择；
上游修复后翻参数即切。④agnocast 接线可进一步绕开 DDS 路径的不确定性。

## 2026-11-07 ④agnocast 接线实施与终判

**工程实施**（全部完成）:
- ENABLE_AGNOCAST=1 重编 autoware_cuda_pointcloud_preprocessor（宏入三目标
  flags, CMake 缓存不感知环境变量 → 需清包 build 目录强制重配——坑已记录）
- heaphook 2.4.1 从源码构建: agnocast_heaphook 为 Rust crate + vendor 目录
  缺失 + 网络受限 → 从本机 cargo 缓存手工 vendor 五 crate（libc/rlsf/cfg-if/
  const-default/rustversion）+ 手写 .cargo-checksum.json, --offline 构建成功,
  版本串 2.4.1 与 agnocastlib 精确匹配（/opt 旧 heaphook 2.3.3 会拒载）
- 台架: agnocast_component_container_cie + LD_PRELOAD 新 heaphook +
  use_cuda_pipeline:=true 生产链

**终判数据**:
| 项 | DDS 路径 | agnocast 路径 |
|---|---|---|
| 装载/异常 | 5/5, 0 | 5/5, 0 |
| null 刷屏 | 0-数千（run-to-run 方差）| **0（传输清洁度被 agnocast 解决）** |
| **concat 速率** | 2.59Hz | **2.07Hz——未改善** |
| GR3D | avg 12.9%/max 99% | avg 5.1%/max 9%（低负载轮次）|

**结论**:
1. 吞吐回归 **与传输层无关**（DDS/agnocast 均 ~2Hz）——坐实瓶颈在 CUDA
   concat matcher 内部（null 跳帧+周期复位），唯一解=上游 matcher 修复
   （issue 证据包已备）。agnocast 解决的是传输清洁度（null 消失）,不解决吞吐。
2. 感知侧两滤波（降采样/地面分割）在 0.53.2 **无 agnocast 支持**（降采样无
  agnocast 代码路径; 地面分割上游已移除 #11960）→ agnocast 无法使能它们,
  需上游为这些节点补 agnocast 订阅路径。
3. ④工程资产保留: agnocast 化构建配置 + heaphook 2.4.1 vendor 构建法 +
  agnocast 容器台架脚本, 上游补齐后即用。

**票17 终态**: GPU 化的工程侧（开关/修复/验证/agnocast 构建）全部就绪;
三个开关默认关的 blocker 全部为上游缺陷（concat matcher 吞吐 + negotiated
传输 + 多字段透传/agnocast 缺支持）, 已逐一实证并有证据包。当前稳定态
= CPU 预处理 + TRT GPU 推理（功能完整可出车）; GR3D 2× 提升的实验态证据
在案, 上游任一缺口修复后翻参数即得。

## 2026-11-07 上游提交包就绪（提交动作需用户 GitHub 账号）

- 本机无 gh/token/匿名 POST 不可行（gh-proxy 仅代理 git/fetch）→ 提交包
  upstream-issue-submission-ready.md（英文标题+正文可直接粘贴, 两补丁文件
  已按 0.53.2 基线生成）+ 用户两分钟提交步骤 + 修复合入后的翻默认值复测流程
- 上游 merge 后动作序列已在包内备案: ①concat 修复→use_cuda_pipeline 翻
  true+L1 复测 ②传输修复→cuda_pointcloud_preprocessing 翻 true ③透传/
  下游加固→use_cuda_ground_segmentation 翻 true; 每步宿主 tegrastats GR3D
  + cgroup 计费回填本票

## 2026-11-07 深挖修正与剩余嫌疑（自查有错必纠）

- **撤回"时戳互差 36.6s/1.17s"证据**: 探针以 BEST_EFFORT 晚加入大流量话题,
  各话题 discovery 完成时刻不同 → "首见时戳差"实为到达差, 非数据差。
  该证据作废, 时戳匹配窗假设不再成立。
- matcher 代码确认 CPU/CUDA 共享（cuda_collector_matcher.cpp 只是
  AdvancedCollectorMatcher<CudaPointCloud2Traits> 显式实例化）→
  "matcher 行为不一致"表述不精确: 代码同源, 差异在**实例化的 traits 层**
  （collector 生命周期里的 CUDA mem pool 分配/CudaBlackboardSubscriber
  投递节奏）
- get_transform_to_output_frame 确认: frame_id==output_frame 直接返回单位阵,
  drop 路径对 base_link 标注的输入不可达——null 警告的直接成因仍待上游级
  调试（collector 生命周期与 traits 分配交互）
- **剩余嫌疑收敛**: CUDA traits 的 collector 分配/投递节奏（match 代码同源
  前提下, 2.x Hz vs 7.2Hz 的唯一差异层）
- 对上游 issue 包的修订方向: 删除时戳互差论据, 换为"同 matcher 模板、
  差异在 CUDA traits 实例化层"的精确表述（upstream-issue 文件待改）

## 2026-11-07 突破: "吞吐回归"与"negotiated 缺口"双双证伪——根因是诊断台架未带调优 DDS

**决定性对照 (v13)**: 同一 CUDA 生产链, 仅把 CYCLONEDDS_URI 从"清空(默认
配置)"换为生产调优配置 (票10 FragmentSize32kB+WhcHigh8MB) → concat
**2.59Hz → 6.92Hz** (CPU 链同级)! 此前 v1-v12 全部诊断台架都清了 URI →
多 MB 消息投递塌陷 → collector 饿死 → 一系列"回归/崩溃"观测。

**归因大修正** (证伪记录, 有错必纠):
- "0.53 CUDA concat 吞吐回归 2.6×" → **诊断伪影**, 非上游缺陷
- "negotiated 传输投递损坏消息致 roi_cluster_fusion SIGABRT (v9-v12)" →
  混杂归因: v14 (全CPU+调优DDS) 该进程依然死 → 与 CUDA 开关无关; 其死因
  = **相机投影器初始化段错误** (CameraProjection::initialize + camera_02
  camera_info_fixed 内容, "Still initializing ROI 1" 后 -11), 融合关即无
- 时戳互差 36.6s → 探针 discovery 伪影 (已撤)

**v18 全绿稳定态** (调优DDS + 感知CUDA全开 + 融合关 + 三修复):
- 20 节点装载 0 异常; **零意外死亡**; row_step 0; concat+rect 探针流 ✓
- map_based_prediction 配置修复生效 (launcher 树 yaml 补
  lane_change_path_suppression 键, ca29e899)
- user_stream 补丁落地过程犯错一次 (filter 先于 subscriber 构造的顺序
  颠倒 → v17 SIGSEGV), 即刻修正 (v18 无崩溃)

## 当前默认值终态与剩余工作

| 开关 | 默认 | 状态 |
|---|---|---|
| use_cuda_pipeline (传感链) | **false** | 调优 DDS 下 L1 已验 6.92Hz ✓; **全栈路径的 arg 转发未接线** (component_sensing→tier4_sensing_component→sensor kit 两层), 接完翻 true |
| cuda_pointcloud_preprocessing | **true** | v16/v18 全绿 ✓ |
| use_cuda_ground_segmentation | **true** | v16/v18 全绿 ✓ + user_stream/row_step/空云三修复 |
| use_camera_lidar_fusion | **false** | roi_cluster_fusion 投影器段错误 (CameraProjection+camera_02 有理畸变内容), 独立缺陷待 gdb (相机接线 ROI 流已单独验证 ✓) |

**待办**: ①全栈传感链 CUDA 转发接线+翻默认 ②roi_cluster_fusion 段错误
gdb 定位 ③上游 issue 包按"诊断伪影"结论再修正 ④用户出车批验证稳定态

## 2026-11-07 v19 终态: 全 GPU 生产形态验证通过 ✓

**配置**: use_cuda_pipeline=true(全栈三层贯通) + 感知降采样 CUDA true +
地面分割 CUDA true + 融合检测 false(独立缺陷隔离) + 调优 DDS(生产 compose
默认) + 全部四修复。
**结果**: 全栈 CUDA 传感 5 节点装载 0 异常; rect ~10Hz / concat 流动正常
(探针形态与 7Hz 一致); 零崩溃零意外死亡 (仅 vanjee 无硬件预期项);
GR3D avg 8.2% / max 32% (融合关+无 TRT 目标流时的稳定负载)。
**结论**: 『充分调用 GPU』在稳定生产配置中成立——传感预处理全链 GPU、
感知降采样/地面分割 GPU、TRT 推理 GPU。
**遗留三项** (均有独立工单位置): ①融合检测投影器段错误 (gdb 定位, 修后翻
use_camera_lidar_fusion=true 获得 yolox/ROI 链) ②objects 末级 map TF
(裁剪栈固有, 真车自解) ③上游 issue 包按"诊断伪影"结论定稿提交。

## 2026-11-07 零拷贝中间件(agnocast)正确实验: 7.91Hz ✓ 超越 DDS

**此前 2.07Hz 实验被污染**（输入侧 bag 走未调优 DDS → prep 输入端挨饿,
与 agnocast 传输无关）。正确实验（调优 DDS 输入侧 + agnocast 容器 +
heaphook 2.4.1 + ENABLE_AGNOCAST 构建）:

| 传输 | concat 速率 | null |
|---|---|---|
| DDS (CudaPointCloud2) | 6.92Hz | 0-数千(方差) |
| **agnocast 零拷贝** | **7.91Hz** | **0** |

- agnocast 零拷贝在正确配置下**超越 DDS ~14%** 且无 null——传感链的
  更优传输形态
- 生产化三件套: ENABLE_AGNOCAST=1 构建(已验) + LD_PRELOAD heaphook
  2.4.1(路径与匹配版本已固化) + agnocast_component_container_cie 容器
  (pointcloud_container.launch.py 原生支持 use_agnocast 开关)
- 当前 install 为 agnocast 编译版; 生产默认走 DDS 6.92Hz, agnocast 切换
  = launch 传 use_agnocast:=true (一行)

## 2026-11-07 终态: 生产全栈 agnocast 零拷贝 ✓ (用户确认切换)

**接线**（ca308f1d + 95ff0f78 + ea917178/775d4bf4）:
- 真正的容器发射点 = **eqm5 入口自身的容器 include** (component 文件的
  launch_pointcloud_container 默认 false 从不发射——v21c 铁证)
- 入口传 use_agnocast=1 + heaphook 2.4.1 路径 + fork/launcher 两侧
  pointcloud_container.launch.py 补声明转发 (上层传值会被子 launch 的
  环境变量回退吞掉——两处 overlay 教训)
- 传感链包 ENABLE_AGNOCAST=1 构建 (vendor 法已固化)

**v22 生产全栈实测**: agnocast_component_container_cie 运行 ✓, 版本匹配 ✓,
11 节点 0 异常, concat 6.48Hz (全栈并发负载下, 单链实验 7.91Hz), null
213 条 (全栈现象, 两种传输都有, 非传输特定), GR3D max 22%。
**agnocast 构建即当前 install 形态** (DDS 构建已让位)。

**零拷贝终态结论**: 已实现+已验证+已切生产。三档传输实测:
DDS默认 ~2.6Hz(不可用) / DDS调优 6.92Hz / **agnocast 7.91Hz(单链)·6.48Hz(全栈)**

## 2026-11-07 全栈 A/B 终判: 生产回退 DDS (agnocast 仅保留为选项)

用户质询"切零拷贝后全栈反而降了"触发缺失的对照组测量 (同栈同条件, 唯一
变量=传输):

| 配置 | concat 速率 |
|---|---|
| 全栈 DDS (调优) | **7.183 Hz** |
| 全栈 agnocast (零拷贝) | 6.483 Hz (-10%) |
| 单链 DDS | 6.92 Hz |
| 单链 agnocast | 7.91 Hz (+14%) |

**结论**: agnocast 的增益与损耗都真实——单链(纯传感+TF)零拷贝赢 14%;
全栈时输 10%, 机理 = agnocast 容器 (cie 执行器) 同时承载 ~15 个非
agnocast 的常规 rclcpp 感知节点, 其执行器调度效率低于 component_container_mt,
抵消并超过了零拷贝省下的 memcpy。**agnocast 只覆盖传感链内部跳, 不覆盖
感知边界, 全栈态净收益为负**。

**生产决策**: use_agnocast=0 (已回退, 入口一行参数), 传感链 DDS 编译版
install ✓, 全栈 7.183Hz 为当前稳定态。agnocast 保留为文档化选项:
单链/传感独立场景或上游补齐感知节点 agnocast 支持面后可再启用。

## 2026-11-07 拆分容器试验与回退（终局）

假设"agnocast 容器只装传感节点、感知走独立 mt 容器"能兼得两者增益:
- v24 实测: 拆分后 concat **6.213Hz** — 未超过共享容器 DDS 的 7.18Hz
- 判定: 全栈态 concat 速率受 GPU/负载竞争约束(传感/感知 CUDA 节点共享
  GPU), 传输与容器划分的增益被竞争掩盖; **v23 共享 mt 容器+DDS (7.18Hz)
  仍是最优配置**
- v25 复现 ✓: 配置 A 恢复后 concat 7.137Hz (rect 流正常)
- 已回退: use_agnocast=0 全局、共享容器结构还原 (0cc68db1)
- agnocast 全套资产保留(单链场景 7.91Hz 已证), 文档化选项

**传输终局三档**: DDS 默认 ~2.6Hz / **DDS 调优 7.18Hz(生产)** /
agnocast 单链 7.91Hz(选项)。零拷贝问题的完整答案: 生产用调优 DDS,
agnocast 留给传感独立场景。

## 2026-11-07 v27 归因终局: "agnocast 全栈 -10%" 机理闭环 (用户质询触发)

用户质询"回放环境没有真实大批量传输, 为什么零拷贝反而更慢"→ 三层钻取:

**① 前提纠正 (实测)**: 回放环境输入侧单路 4.78 MB/条 × 49.63 MB/s,
四路 ≈200 MB/s 正在过 DDS——回放数据量与实车同级, "回放没有大批量
传输"不成立, 答案不在环境。

**② 关键路径考古 (源码)**: v22 的 agnocast 改造实际只覆盖 bag→前处理
4 条输入订阅 (AUTOWARE_CREATE_SUBSCRIPTION 宏切换)。而真正的帧率链
preproc→concat→groundseg→centerpoint 两端都是 cuda_blackboard——
v22 时 libcuda_blackboard.so 零 agnocast 符号 (nm -D 实证), 未带宏编译,
输出发布从未走 agnocast。**该链在两种形态下都走 cuda_blackboard 同进程
零拷贝** (negotiated 路径: 16 字节实例 ID + 注册表直取 GPU 指针,
cuda_blackboard_subscriber.cpp:55-87)。= GPU 化改造早已拿走零拷贝收益,
agnocast 在关键路径上无可赚, 反而新增: 输入桥 4.78MB×40/s 的 shm 拷贝 +
线程跳转 (空云 213 vs 171, 时序偏移佐证) + heaphook 全进程挂钩。

**③ 执行器洗冤 (同日双跑对照)**: 此前"cie 执行器拖慢感知 -10%"假设
**证伪**——agnocast_env 的 use_multithread=true 仍解析为 CIE
(线程-per-回调组, 实测 45 线程 vs mt 26), 用 container_*_override 新
launch 通路 (OpaqueFunction, 两树同步: fork + launcher) 做同日 A|B:

| 配置 (同日同 bag 同条件) | rect | concat | 地面分割 |
|---|---|---|---|
| A' mt + DDS (生产形态) | 4.90 | **7.998** | 7.518 |
| B' CIE + DDS + 无heaphook | 4.905 | **8.000** | 7.765 |

**执行器完全持平 (8.00 vs 8.00)**。其余裁决: 普通 component_container
(纯单线程) 全栈塌到 ~1.4Hz (串行化数学: 每帧 ~140ms 工作求和), CIE 因
线程-per-回调组模型免于此难; objects/聚类探针缺失为台架固有伪影 (无
定位→无 map TF→lanelet 拦截; 融合关→无 yolox), 两形态一致。

**拆分容器 6.21Hz 机理补全**: 拆分使 concat→感知跨进程, cuda_blackboard
从 negotiated 16 字节路径跌落 compatible 全消息序列化路径
(cuda_blackboard_subscriber.cpp 双路设计), 伪影级损失。B' 轮同款
"instance id not in blackboard" 错误出现 1 次 = 同进程时序竞态样本。

**修正后的结论**: v22 全栈 -10% = agnocast 输入桥开销 (主) + heaphook
(次, 无 publisher 时为纯透传) —— 执行器无罪。L1 单链 +14% 存疑: 对照臂
DDS 配置态存疑 (L1 台架脚本 CYCLONEDDS_URI= 清空), 且执行器因素已被
排除, 该增益大概率是 "agnocast shm > 未调优 DDS" 而非 "agnocast > DDS",
**降级为待复测**, 不再作为 agnocast 优势证据引用。

**生产形态今日复核**: 默认参数即生产配置 (A' 轮), concat 8.0Hz, 地面
分割 7.5Hz——票据记录的 7.18Hz 为当日基线, 波动带 7.1~8.0。
agnocast 维持文档化选项; launch 通路 container_*_override/use_multithread
默认值惰性, 生产行为不变。

## 2026-11-08 附录: intra-process comms 运行时核验(用户质询)

**配置层**: preproc 输入订阅(USE_AGNOCAST 未定义分支 use_intra_process_comm=Enable)
+ cuda_blackboard 发布器(publisher.cpp L37)/订阅器(subscriber.cpp L55)双侧
IntraProcessSetting::Enable——全部开启。

**运行时**(生产全栈 5 轮日志, v27a/v27b/v2/fin/ip):
- centerpoint + cuda_scan_ground_segmentation_filter: **每轮协商成功**切上
  实例ID零拷贝路径("negotiation type succeeded"/"negotiated message has
  been received" INFO 各×2/轮)
- concat: 每轮 1 拍启动回退("compatible callback was called" WARN_ONCE×1,
  上游自注 "temporal measure") + 1 次 instance-id 查询未命中(ERROR×1)。
  **实例ID能到达 concat 订阅器本身即证明其输入走协商通道**
  (compatible 订阅者收不到实例ID); 稳态=零拷贝, 回退仅启动协商窗口一拍
- /cuda 实例ID通道在 DDS 上不可见属设计(只投递给协商参与者), 外部 hz 探针
  看不到≠未工作
- 跨进程链路(bag→前处理×4、decompress 容器→感知、跨容器边界)无
  intra-proc 可言, 设计如此

**判定: 生产形态 intra-process 零拷贝主链路开启且经运行时证实。**

## 2026-11-08 附录2: 空云率单路归因闭合(bag 离线分析, 免探针)

timesync_report.py 对回放包 eqm5_20261104_160154 (594.3s) 的四路雷达帧数:
- front 5467 帧 (9.20Hz) / rear 5435 帧 (9.15Hz)
- right 4474 帧 (**7.53Hz**) / left 3225 帧 (**5.43Hz**) ← 源缺损
- 各源戳 vs IMU excursion 最大 +390~480ms

**判定**: 空云根因 = 录包本身丢帧(左/右雷达源帧率缺损 + 戳离群) × concat
"四源齐达"同步语义——缺源时刻输出空云。空帧全程均匀分布(探针 100s 窗口
86 个 ≈0.9/s)与源缺损的慢性特征吻合, 非启动瞬态、非栈缺陷。
**实车源 10Hz 正常时该问题应消失, 出车批验证。探针 v3 放弃(写文件反复
损坏, 收益不再值得)**。

## 2026-11-08 附录3: 融合输出链路端到端 hz 达标(三连复现)

use_camera_lidar_fusion:=true 全栈 ×3 轮:
- rois0 (yolox): 6.05~6.39 Hz
- clustering (融合激光输入): 7.09~7.62 Hz
- **fused clusters (端到端输出): 6.67~7.09 Hz, 750~860 KB/s, 单帧 45~130KB**
- 融合节点全程存活; 死因仅 vanjee×4 良性
→ **融合链复活确认; 默认值翻转只欠一次独立台架/出车验证窗口**。

## 2026-11-09 实车单链 A/B: agnocast 无增益, 传输层在实车态不构成瓶颈

用户质询"agnocast 只在 bag 上测过, 实车输入下没测过"触发补测 (车在车上,
真实四雷达 10Hz UDP 流直喂传感链, launch_driver:=false, CUDA 链, 调优 DDS
配置统一, 新脚本 /home/nvidia/l1_live_ab.sh):

| 配置 | concat 速率 | processing_time | 产物目录 |
|---|---|---|---|
| 实车 DDS (调优) | **1200 条 @ 10.00Hz** | 3.4~85.4ms | l1_live_dds_20261109_151455 |
| 实车 agnocast (使能编译+cie+heaphook2.4.1) | 1199 条 @ 9.99Hz | 3.4~69.0ms | l1_live_agnocast_20261109_153509 |

**两个关键发现**:
1. **实车态传输层不是瓶颈**: 两种传输 concat 都跟满 10Hz 输入 (台架 bag 态
   DDS 6.92 / agnocast 7.91 的差异在实车态消失——bag 回放的录制间隙/抖动
   才是台架 concat 限速的输入侧根源, 真实雷达流无此问题)。
2. **agnocast 快路径在现拓扑下用不上** (日志直接证据): vanjee 雷达驱动是
   DDS 发布, agnocast 使能的 prep/concat 订阅端收不到 agnocast 发布方, 每
   帧走 `The compatible callback was called (performance loss)` 的 DDS 兼容
   回退——B 组实质是 DDS 回退路径, 与 A 组持平自洽。agnocast 真正生效需
   发布方也 agnocast 化 (vanjee 驱动无此支持; 上游 wrapper 只覆盖订阅侧)。

**结论**: 实车生产维持调优 DDS (与 v27 终局一致); agnocast 的实车启用前
提 = 发布侧支持, 属上游工作, 本仓不排期。构建法与回退 (rm -rf build + 无
env 重编) 已在本日复演一遍, 全流程可重复。

**台架纪律新增**: pkill 自匹配坑第三次复发 (kill cie 时命令文本含进程名
被自杀, exit 143), 括号技巧 `[a]gnocast_component_container_[c]ie` 必须
成为肌肉记忆。

## 2026-11-09 实车 A/B 勘误：B 组实为 DDS 回退路径（wrapper 库 use_agnocast 恒假）

2026-11-10 vanjee 改造时发现：/home/autoware install 的 wrapper 库编译 flags
**无 USE_AGNOCAST_ENABLED**（flags.make 实证）→ 库内 use_agnocast() 恒 false →
wrapper 自由函数 create_publisher 永远回退 DDS（ROS2Publisher）。

**勘误**：昨天 B 组"agnocast 9.99Hz"的 compatible-callback 警告（DDS 兼容
回退）同根因——B 组从创建发布器起就没离开过 DDS，A/B 持平的真正解释是
**两组实为同一传输**，"agnocast 无增益"结论保留但机理表述修正：不是
agnocast 快路径慢，是**快路径根本没被走到**（上游 wrapper 库构建漏宏）。

**影响面**：昨天票据的"B 组 9.99Hz"数据有效但定性为 DDS；主树 wrapper 库
重编（带 USE_AGNOCAST_ENABLED）后再跑 A/B 才是真正的 agnocast vs DDS。
