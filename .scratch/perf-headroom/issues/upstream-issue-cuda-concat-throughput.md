# 上游 issue 草稿: CudaPointCloudConcatenateDataSynchronizerComponent 吞吐回归 (0.53)

> 状态: 证据包就绪, 未提交 (gh-proxy 可达后可自提; 或由维护者按此复现)
> 复现环境: Jetson AGX Orin 64GB, JP6.2/R36.4.7 (aarch64), Ubuntu 22.04 容器,
> CycloneDDS (默认配置, URI 清空), autoware_universe 0.53.2 + autoware_core
> 1.10.0 + cuda_blackboard 0.5.0

## 现象

4 路激光雷达 (10Hz each) 点云预处理流水线中, `CudaPointCloudConcatenateDataSynchronizerComponent`
(advanced matching 策略) 的同步输出仅 **2.59Hz**; 同 bag 同参数下, CPU 版
`PointCloudConcatenateDataSynchronizerComponent` 达 **7.2Hz**。
0.51 同代码形态 (cuda prep 5 节点) 曾与 CPU 链打平 (6.5Hz)。

## 关键测量 (排除非嫌疑项)

| 检查项 | 结果 | 结论 |
|---|---|---|
| 各 cuda_pointcloud_preprocessor 单帧处理耗时 | front 2.1ms / rear 3.2ms / left 0.9ms / right 0.8ms | **非算力瓶颈** (GR3D max 28%) |
| 各路 pointcloud_cuda 输出速率 | front 9-10 / rear 10 / left 5.5-6.6 / right 6.6-8.9 Hz | **速率随负载波动, 呈被下游消费速率反压特征** |
| concat debug processing_time_ms | mean 3.77ms, **max 947ms** | 同步周期偶发长停顿 |
| 输入时戳 | ~~实测撤回~~ (探针 BEST_EFFORT 晚加入的 discovery 伪影, 非数据差) | 不再作为论据 |
| `transformed_raw_points[...] is nullptr, skipping pointcloud publish` | 对全部四源间歇出现; null 跳帧率与低输出率相关; **run-to-run 方差** (一轮 0 null 仍 2.59Hz) | **直接限速项** |

## 核心疑点

1. `cuda_combine_cloud_handler` 的逐源 `transformed_raw_points` 间歇为 null
   → 整帧跳过 (`skipping pointcloud publish`)。null 率波动与 DDS 到达时序/
   集合器状态相关, 但即便无 null 轮次输出率仍显著低于 CPU 版 → collector/
   matcher 内部另有周期性 Reset/超时路径。
2. matcher 代码 CPU/CUDA 同源 (AdvancedCollectorMatcher<CudaPointCloud2Traits>
   为共享模板的显式实例化), 差异只能在 **CudaPointCloud2Traits 实例化层**
   (collector 生命周期的 CUDA mem pool 分配 / CudaBlackboardSubscriber 投递
   节奏)——同代码同参数同输入, 2.x Hz vs 7.2Hz 的唯一剩余差异层。
3. `keep_input_frame_in_synchronized_pointcloud: true` + `has_static_tf_only: true`
   配置下逐源变换本应恒等, transformed_raw_points 不应为 null。

## 复现要点

- 输入: 4 话题 PointXYZIRCAEDT (34B/点, ~20 万点/帧), 10Hz, BEST_EFFORT
- concat 参数: advanced matching, noise_window ±50ms, timeout 0.2s,
  queue 5, keep_input_frame=true, has_static_tf_only=true
- 对比实验: 同 bag 先后跑 CPU 13 节点链与 CUDA 5 节点链 (我们的
  use_cuda_pipeline 开关, 形态移植自本包 example)

## 附带修复建议 (已在本地验证有效, 可随 issue 一并提交)

1. `cuda_voxel_grid_downsample_filter_node.cpp`: 空点云守卫 (0 点 → 核启动
   配置非法 → std::terminate 杀容器)
2. `cuda_scan_ground_segmentation_filter.cu` extractPoints(): 输出 row_step
   未随 width 重算 (元数据自相矛盾, 下游 CPU 订阅者拒收/崩溃)

## 本地影响与决策

eqm5 生产切 CUDA 传感链的开关 (use_cuda_pipeline) 已就绪并功能验证
(装载/正确性全过), 因本吞吐回归保持默认 CPU; 修复后翻参数即切。
