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
