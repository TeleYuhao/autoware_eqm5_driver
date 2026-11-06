# 上游 issue 提交包（可直接粘贴）

> 目标仓: https://github.com/autowarefoundation/autoware_universe
> 本机无 GitHub 凭据（gh 未安装、无 token、gh-proxy 仅代理 git/fetch 不代理
> API 写），匿名无法建 issue——提交需由有账号者执行，耗时约 2 分钟。
> 中文说明仅本节；issue 标题/正文全英文（上游国际社区惯例）。

## 提交步骤（用户 2 分钟版）

1. 打开 https://github.com/autowarefoundation/autoware_universe/issues/new
2. 标题粘贴: `标题` 一节
3. 正文粘贴: `issue 正文（整段复制）` 一节的代码块内容
4. （可选，提升修复概率）两个补丁文件在
   `.scratch/perf-headroom/issues/upstream-0001-empty-cloud-guard.patch` 与
   `upstream-0002-ground-seg-row-step.patch`，可用 `git apply` 验证后随 PR
   引用提交；若只发 issue，把补丁内容贴到正文末尾亦已包含在正文代码块中
5. 提交后把 issue URL 记入票 17（跟踪上游修复 → 修复合入后按票 17 流程翻
   三开关默认值并复测 GR3D 与 concat Hz）

## 标题

```
[autoware_cuda_pointcloud_preprocessor] CUDA concat throughput regression in 0.53 (2.6 Hz vs 7.2 Hz CPU) + two small fixes: empty-cloud guard & ground-seg row_step
```

## issue 正文（整段复制）

````markdown
### Environment
- Jetson AGX Orin 64GB (aarch64), JetPack 6.2 / R36.4.7, Ubuntu 22.04 container
- autoware_universe **0.53.2**, autoware_core 1.10.0, cuda_blackboard 0.5.0
- CycloneDDS (default config), 4x lidar @ 10 Hz (PointXYZIRCAEDT, 34 B/point, ~200k pts/frame)

### Symptom 1: CUDA concat throughput regression (transport-independent)

`CudaPointCloudConcatenateDataSynchronizerComponent` (advanced matching) synchronizes at **2.59 Hz**,
while the CPU `PointCloudConcatenateDataSynchronizerComponent` with **identical matching parameters**
on the same recorded bag achieves **7.2 Hz**. On 0.51 the same CUDA 5-node pipeline matched CPU throughput (~6.5 Hz).

Measurements that rule out the obvious suspects:
- Per-prep processing time: 0.8–3.2 ms per frame (`debug/processing_time_ms`); GR3D max 28% → **not compute-bound**
- Per-source publish rates dip with load (5.5–8.9 Hz), consistent with back-pressure from the slow consumer
- concat `debug/processing_time_ms`: mean 3.8 ms but **max 947 ms** → periodic sync-cycle stalls / collector resets
- `transformed_raw_points[...] is nullptr, skipping pointcloud publish` appears for **all four sources** intermittently;
  the null-skip rate correlates with the low publish rate. Run-to-run variance observed (one run: 0 nulls, still 2.59 Hz).
- Recorded input stamps have second-level inter-lidar offsets (up to +1.17 s in our bag); the CPU concat matcher
  tolerates this and runs at 7.2 Hz → the two matcher implementations handle large-offset/odd-stamp inputs differently.
- **Transport-independent**: switching the whole sensing chain to agnocast zero-copy (agnocast_component_container_cie,
  heaphook 2.4.1, kmod 2.4.1) yields **2.07 Hz** — same ballpark → the limiter is inside the CUDA concat collector/matcher,
  not in DDS/negotiated delivery.

### Symptom 2 (crash): empty input crashes the whole container

`CudaVoxelGridDownsampleFilterNode` has no empty-input guard: a 0-point cloud (our CPU concat emits ~11% empty frames)
launches the kernel with 0 points → `cudaErrorInvalidValue` at `cuda_voxel_grid_downsample_filter.cu#L363` →
uncaught → `std::terminate` → the shared `pointcloud_container` (hosting ~20 nodes) dies.

### Symptom 3 (metadata): ground-seg output row_step inconsistent

`cuda_scan_ground_segmentation_filter.cu` `extractPoints()` updates `width` to the filtered point count but
copies `row_step` verbatim from the input → `width * point_step != row_step` → downstream CPU subscribers reject/abort
(`Invalid PointCloud: row_step mismatch. Expected: 31648 ... Got: 67248`; roi_cluster_fusion SIGABRT in our bench).

### Proposed fixes (locally verified)

1. Empty-cloud guard in `CudaVoxelGridDownsampleFilterNode::cudaPointcloudCallback`:

```cpp
if (msg->width == 0 || msg->height == 0) {
  RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Empty input pointcloud, skipping filter");
  return;
}
```

2. In `extractPoints()` after `output.width = output_size;`:

```cpp
output.row_step = output_size * output.point_step;
```

With fix 2 applied, the row_step mismatch errors went to zero in our bench.

### Request

- Investigate the CUDA concat collector/matcher cycle-reset path (why it drops to ~2.6 Hz while the CPU matcher sustains 7.2 Hz
  on identical inputs/params), especially the `transformed_raw_points == nullptr` skip path and its interaction with
  large input-stamp offsets.
- Consider the two small fixes above.
````

## 附: 翻默认值复测流程（上游修复合入后执行, 已在票 17 备案）

1. `use_cuda_pipeline:=true` L1 复测: concat Hz 恢复 ≥6.5 且 null=0 → 翻
   pointcloud_preprocessor.launch.py 默认 true（生产切换）
2. 修复 negotiated 缺口（或 agnocast 支持面上游补齐后）: `cuda_pointcloud_preprocessing:=true`
   台架复测 roi_cluster_fusion 存活 + GR3D → 翻默认 true
3. 多字段透传/下游加固后: `use_cuda_ground_segmentation:=true` 台架复测 → 翻默认 true
4. 每步: 宿主 tegrastats 记 GR3D + analyze_l1_cgroup.py 计费, 结果回填票 17
