# 上游 issue 提交包（可直接粘贴）· v3 终稿（2026-11-07 诊断伪影定版 + v27 归因）

> 目标仓: https://github.com/autowarefoundation/autoware_universe
> 本机无 GitHub 凭据（gh 未安装、无 token、gh-proxy 仅代理 git/fetch 不代理
> API 写），匿名无法建 issue——提交需由有账号者执行，耗时约 2 分钟。
> 中文说明仅本节；issue 标题/正文全英文（上游国际社区惯例）。
>
> **v3 定版说明（相对 v2 的证据修订，详见票 17 v27 节）**:
> - 我们最初报告的"CUDA concat 吞吐回归 2.59Hz vs CPU 7.2Hz"已被**撤回**：
>   对照实验证明那些数字全部出自诊断台架清空 `CYCLONEDDS_URI` 后的默认
>   DDS 配置（多 MB 消息投递塌陷）。调优 DDS 下同一条 CUDA 链 7.2~8.0Hz，
>   ≥CPU 匹配器。issue 不再声称吞吐回归，但保留"默认 DDS 配置塌陷"作为
>   对其他用户的避坑提示。
> - 旧稿的 agnocast "transport-independent 2.07Hz" 论据同源（未调优 DDS
>   台架），一并撤回。v27 同日 A/B 另证 CIE 执行器与 mt 执行器全栈持平
>   （concat 8.00 vs 8.00 Hz），执行器因素排除。
> - 保留且真实: ①空云 0 点核启动 → std::terminate 杀容器（附守卫补丁）；
>   ②地面分割 row_step 与 width 不一致致下游拒绝/中止（附修复补丁）。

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
[autoware_cuda_pointcloud_preprocessor] 0-point input crashes the container + ground-seg row_step mismatch (two fixes included); FYI: default CycloneDDS config collapses multi-MB concat throughput
```

## issue 正文（整段复制）

````markdown
### Environment
- Jetson AGX Orin 64GB (aarch64), JetPack 6.2 / R36.4.7, Ubuntu 22.04 container
- autoware_universe **0.53.2**, autoware_core 1.10.0, cuda_blackboard 0.5.0
- CycloneDDS; 4x lidar @ 10 Hz (PointXYZIRCAEDT, 34 B/point, ~200k pts/frame,
  ~4.8 MB/frame, ~190 MB/s aggregate)

### TL;DR: retracted throughput claim, two real defects kept

We initially suspected a CUDA concat throughput regression (2.59 Hz vs 7.2 Hz on the
CPU matcher) and a 947 ms periodic stall in `debug/processing_time_ms`. **We retract
both**: every low number we produced came from a diagnostic rig that had cleared
`CYCLONEDDS_URI`, i.e. the **default CycloneDDS config**. With a tuned config the same
CUDA 5-node pipeline sustains **7.2–8.0 Hz** (>= the CPU matcher on the same bag).
The two real, reproducible defects are below; fixes included. We also document the
DDS-config collapse for anyone replaying multi-MB pointclouds on similar hardware.

### Heads-up for other multi-lidar users: default CycloneDDS config collapses multi-MB delivery

With default settings, 4.8 MB x 10 Hz x 4 sources degrades to ~2.6 Hz end-to-end
(concat output), with concat `debug/processing_time_ms` spikes (mean 3.8 ms,
max 947 ms) and `transformed_raw_points [...] is nullptr, skipping pointcloud publish`
null-skips. Our tuned config restores delivery immediately (same nodes, same bag,
only `CYCLONEDDS_URI` differs):

```xml
<!-- /home/autoware/cyclonedds.xml, cited by CYCLONEDDS_URI -->
<CycloneDDS><Domain><General>
  <Interfaces><NetworkInterface autodetermine="true"/></Interfaces>
</General><CycloneDDSIIPTuning>
  <!-- 4.8 MB messages: 16kB fragments fragment too often; 1MB WhcHigh throttles 190 MB/s flows -->
  <FragmentSize>32kB</FragmentSize>
  <WhcHigh>8MB</WhcHigh>
</CycloneDDSIIPTuning></Domain></CycloneDDS>
```

Controlled A/B (same day, same bag, only the DDS config as variable):
default **2.59 Hz** vs tuned **7.2 Hz** sensing-chain concat; full-stack tuned runs
reproduce at 7.1–8.0 Hz. Also executor-independent: a same-day A/B swapping the
multi-threaded container for the callback-isolated executor container
(`agnocast_component_container_cie`, plain DDS) measured identical concat rates
(**8.00 vs 8.00 Hz**) — the executor is not the limiter.

### Defect 1 (crash): 0-point input crashes the whole container

`CudaVoxelGridDownsampleFilterNode` has no empty-input guard: a 0-point cloud
(our upstream emits ~11% empty frames at full-stack load) launches the kernel with
0 points -> `cudaErrorInvalidValue` at `cuda_voxel_grid_downsample_filter.cu#L363` ->
uncaught -> `std::terminate` -> the shared `pointcloud_container` (hosting ~20 nodes) dies.

### Defect 2 (metadata): ground-seg output row_step inconsistent with width

`cuda_scan_ground_segmentation_filter.cu` `extractPoints()` updates `width` to the
filtered point count but copies `row_step` verbatim from the input ->
`width * point_step != row_step` -> downstream CPU subscribers reject/abort
(`Invalid PointCloud: row_step mismatch. Expected: 31648 ... Got: 67248`;
roi_cluster_fusion SIGABRT in our bench).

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

- Consider the two small fixes above.
- Optionally: a guard or clearer failure mode for 0-point kernel launches in the
  CUDA pointcloud nodes generally (the container-wide `std::terminate` blast radius
  is what makes this one painful).
````

## 附: 翻默认值复测流程（上游修复合入后执行, 已在票 17 备案）

1. `use_cuda_pipeline:=true` L1 复测: concat Hz 恢复 ≥6.5 且 null=0 → 翻
   pointcloud_preprocessor.launch.py 默认 true（生产切换）
2. 修复 negotiated 缺口（或 agnocast 支持面上游补齐后）: `cuda_pointcloud_preprocessing:=true`
   台架复测 roi_cluster_fusion 存活 + GR3D → 翻默认 true
3. 多字段透传/下游加固后: `use_cuda_ground_segmentation:=true` 台架复测 → 翻默认 true
4. 每步: 宿主 tegrastats 记 GR3D + analyze_l1_cgroup.py 计费, 结果回填票 17
