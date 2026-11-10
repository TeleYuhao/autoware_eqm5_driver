# 上游 issue 提交包（可直接粘贴）· v4 终稿（2026-11-10: 并入票 19 ring 序向主案）

> 目标仓: https://github.com/autowarefoundation/autoware_universe
> 本机无 GitHub 凭据（gh 未安装、无 token、gh-proxy 仅代理 git/fetch 不代理
> API 写），匿名无法建 issue——提交需由有账号者执行，耗时约 2 分钟。
> 中文说明仅本节；issue 标题/正文全英文（上游国际社区惯例）。
>
> **v4 变更（相对 v3）**:
> - **新增主案（票 19）: ring_outlier_filter 方位角单向序假设 × 降序输出
>   雷达 = 整台雷达点云被静默剔空**——影响任何 ring 内方位角递减的雷达
>   （我们实测 Vanjee 760 前后雷达为降序, 750 左右为升序; 混装即半数雷达
>   隐身, 无任何告警）。CPU 与 CUDA 两版同病, 补丁各一行（upstream-0003）。
>   该案比空云崩溃更值得上游修: 崩溃有噪声易发现, 静默剔空只表现为
>   "检测变差", 极难归因。
> - 保留 v3 两案: 空云 0 点核启动杀容器（upstream-0001）、地分 row_step
>   不一致（upstream-0002）。
> - 保留 v3 撤回声明与 DDS 默认配置塌陷避坑段（证据修订详见票 17 v27）。

## 提交步骤（用户 2 分钟版）

1. 打开 https://github.com/autowarefoundation/autoware_universe/issues/new
2. 标题粘贴: `标题` 一节
3. 正文粘贴: `issue 正文（整段复制）` 一节的代码块内容
4. （可选）三个补丁文件随 PR 引用:
   `upstream-0003-ring-filter-azimuth-order.patch`（主案, CPU+CUDA）、
   `upstream-0001-empty-cloud-guard.patch`、`upstream-0002-ground-seg-row-step.patch`
   （均在 `.scratch/perf-headroom/issues/`）
5. 提交后把 issue URL 记入票 19（跟踪上游修复）

## 标题

```
[pointcloud_preprocessor] ring_outlier_filter assumes ascending azimuth per ring — silently culls ENTIRE lidars with descending-order drivers (CPU + CUDA, one-line fix each); plus: 0-point input kills container, ground-seg row_step mismatch
```

## issue 正文（整段复制）

````markdown
### Environment
- Jetson AGX Orin 64GB (aarch64), JetPack 6.2 / R36.4.7, Ubuntu 22.04 container
- autoware_universe **0.53.2**, autoware_core 1.10.0, cuda_blackboard 0.5.0
- Mixed fleet of 4 lidars: Vanjee 760 (front/rear) + Vanjee 750 (left/right), @10 Hz,
  PointXYZIRCAEDT, ~200k pts/frame per lidar

### Defect 1 (silent data loss, main case): ring_outlier_filter culls entire lidars for descending-azimuth drivers

`RingOutlierFilterComponent::faster_filter` (CPU,
`sensing/autoware_pointcloud_preprocessor/src/outlier_filter/ring_outlier_filter_node.cpp`)
and `ringOutlierFilterKernel` (CUDA,
`sensing/autoware_cuda_pointcloud_preprocessor/.../outlier_kernels.cu`) both walk
each ring assuming **ascending azimuth**: `azimuth_diff < 0 → +2π wrap`, then
"same segment if diff < ~1°". For a lidar whose per-ring points arrive in
**descending** azimuth order (measured on Vanjee 760: consecutive points 656→657
strictly decreasing; Vanjee 750 on the same vehicle is ascending), every adjacent
pair wraps to ≈2π, breaks the segment walk, and produces 1-point segments — all
below `num_points_threshold` (4) — so **every point is classified as an outlier
and the whole cloud is removed**, with no warning anywhere.

Evidence chain (our vehicle):
- Quadrant sampling after concat: right lidar 94% of points, **front/rear = 0**
- Stage widths: front 151261 → 0 at the ring stage; rear 152661 → 0 (a healthy
  lidar shows a small cull, e.g. 38942 → 37746)
- Per-lidar azimuth ordering probe: 760 descending, 750 ascending — matches
  exactly which lidars survive

Fix (one line each, locally verified — patched cloud 64k → **364k pts**, all four
lidars restored; CUDA chain 337–362k sustained):

```cpp
// CPU, after the existing negative-wrap line; CUDA kernel identical
azimuth_diff = azimuth_diff > M_PI ? 2 * M_PI - azimuth_diff : azimuth_diff;
```

Taking the complementary angle makes the walk order-agnostic (works for both
ascending and descending drivers). Full diffs vs 0.53.2 for both files available
in `upstream-0003-ring-filter-azimuth-order.patch`.

Why this matters upstream: a crash is loud; this one is **silent** — half the
lidars simply vanish from the concatenated cloud and the only visible symptom is
"performance seems worse", which makes it very hard to attribute.

### Defect 2 (crash): 0-point input crashes the whole container

`CudaVoxelGridDownsampleFilterNode` has no empty-input guard: a 0-point cloud
(our upstream emits ~11% empty frames at full-stack load) launches the kernel with
0 points -> `cudaErrorInvalidValue` at `cuda_voxel_grid_downsample_filter.cu#L363` ->
uncaught -> `std::terminate` -> the shared `pointcloud_container` (hosting ~20 nodes) dies.

Guard:

```cpp
if (msg->width == 0 || msg->height == 0) {
  RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Empty input pointcloud, skipping filter");
  return;
}
```

### Defect 3 (metadata): ground-seg output row_step inconsistent with width

`cuda_scan_ground_segmentation_filter.cu` `extractPoints()` updates `width` to the
filtered point count but copies `row_step` verbatim from the input ->
`width * point_step != row_step` -> downstream CPU subscribers reject/abort
(`Invalid PointCloud: row_step mismatch. Expected: 31648 ... Got: 67248`;
roi_cluster_fusion SIGABRT in our bench).

Fix after `output.width = output_size;`:

```cpp
output.row_step = output_size * output.point_step;
```

### Heads-up for other multi-lidar users: default CycloneDDS config collapses multi-MB delivery

With default settings, 4.8 MB x 10 Hz x 4 sources degrades to ~2.6 Hz end-to-end
(concat output), with concat `debug/processing_time_ms` spikes (max 947 ms) and
null-skips. A tuned config (FragmentSize 32kB, WhcHigh 8MB) restores 7.2–8.0 Hz on
the same nodes/bag. Executor-independent (mt vs callback-isolated container: 8.00
vs 8.00 Hz). We initially misattributed this to a CUDA concat regression and
retracted it — details only to save others the same detour.

### Request

- Consider the three small fixes above (patch files ready, all locally verified).
- Optionally: a guard or clearer failure mode for 0-point kernel launches in the
  CUDA pointcloud nodes generally.
````

## 附: 翻默认值复测流程（上游修复合入后执行, 已在票 17 备案）

1. `use_cuda_pipeline:=true` L1 复测: concat Hz 恢复 ≥6.5 且 null=0 → 翻
   pointcloud_preprocessor.launch.py 默认 true（生产切换）
2. 修复 negotiated 缺口（或 agnocast 支持面上游补齐后）: `cuda_pointcloud_preprocessing:=true`
   台架复测 roi_cluster_fusion 存活 + GR3D → 翻默认 true
3. 多字段透传/下游加固后: `use_cuda_ground_segmentation:=true` 台架复测 → 翻默认 true
4. 每步: 宿主 tegrastats 记 GR3D + analyze_l1_cgroup.py 计费, 结果回填票 17
