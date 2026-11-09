# 票 19: ring_outlier_filter 单向方位角假设 × Vanjee 760 降序输出 = 前后雷达整云剔空

- created: 2026-11-08
- status: 已修复(CPU 链)+ CUDA 链同源待修
- labels: ready-for-agent

## 现象

用户 RViz 观察拼接点云只有左右侧雷达。象限采样证实: 拼接云 33539 点中
right 占 94%、front 1.1k、**rear=0、left=0**; CUDA 与 CPU 链完全一致。

## 证据链(逐级排除)

1. 四路 raw 均健康: front 147k/rear 152k/左 29k/右 42k 点, frame_id/戳/
   azimuth(0~2π rad)/time_stamp(0.1s 帧) 全部正常。
2. 逐级宽度: crop/mirror 级全通过, **ring_outlier_filter 级整云剔零**
   (front 151261→0, rear 152661→0; 右 38942→37746 正常小剔)。
3. 参数/TF/帧名四路完全一致 (ros2 param dump diff 仅节点名; TF 树
   view_frames 全 16 对在)。
4. **关键差异**: Vanjee 760(前/后) ring 内点按**方位角递减**排列
   (656/657 对降序), Vanjee 750(左/右)按**递增** (281/282 升序)。

## 根因

`ring_outlier_filter_node.cpp faster_filter()` 游走算法假定 ring 内
方位角**递增**: `azimuth_diff<0 → wrap +2π` 后判 <1° 同段。降序数据的
相邻差 wrap 后 ≈359.8°, **每对相邻点都断段** → 单点段全部低于
num_points_threshold(4) → 判野点 → 整云归零。

## 修复(已验证)

取补角一行, 双向序均成立
(`upstream-0003-ring-filter-azimuth-order.patch`):

```cpp
azimuth_diff = azimuth_diff > M_PI ? 2 * M_PI - azimuth_diff : azimuth_diff;
```

重编 autoware_pointcloud_preprocessor 后实测: 拼接云 64k→**364k 点**,
front 5%/rear 5%/left 44%/right 45%, 四雷达全显 (RViz 同步确认)。

## 连带影响与待办

- **生产 CUDA 链同源**: cuda 版 ring_outlier(GPU) 同样按序游走, 前后
  雷达同为 0——即当前生产形态传感链实际只有左右两路在贡献数据, 历次
  concat 0.88MB 读数即两路侧雷达。**出车批前需修 CUDA 版或临时切 CPU 链**。
  CUDA 修复若 organize 已排序则 GPU ring 逻辑同取补角一行; 未排序需先
  排序或 GPU 核内适配。
- concat 匹配参数放宽至 window 0.15/timeout 0.45 (源间戳抖动实测
  median 25-31ms p90 33-124ms; 实车授时后可收紧回 0.05/0.2)
- RViz Fixed Frame map→base_link (无定位演示形态)
- 上游 issue: 本案 + 空云守卫 + row_step 三件打包提交
  (submission-ready v4 需更新并入本案)

## 历史归因修正

票 17 附录 2 "空云=录包丢帧" 结论需修正: 录包丢帧(left 5.4Hz/right
7.5Hz)只解释**缺源空帧**; **前后两路整云剔零**是本案 bug, 两者叠加。

## 2026-11-08 CUDA 版修复完成(生产形态恢复四雷达)

- `outlier_kernels.cu ringOutlierFilterKernel` L53 同款单向假设, 同款补角
  一行修复, 重编 autoware_cuda_pointcloud_preprocessor (BUILD_EXIT=0)
- CUDA 链(生产形态)复测: 拼接云 33.7万~36.2万点, **front 4~5% / rear
  4~8% / left 42~46% / right 44~46%**, RViz 正常, 四雷达全显
- **速率取舍(预期内)**: concat 3.9Hz(此前 7~8Hz)——匹配窗口 0.15/超时
  0.45 下 collector 等最慢源(left 输入 3.7~5.4Hz), 输出节奏被其限频;
  数据完整性换节奏。实车授时门控生效(源间差 <30ms)后收紧回 0.05/0.2
  即恢复全速率, yaml 内已注释标注
- **历史读数修正**: 此前生产 concat 0.88MB/7~8Hz 读数 = 仅左右两路侧
  雷达(前后整云被剔); 出车批前的基线认知需按"四路 3.9~7Hz"重建
