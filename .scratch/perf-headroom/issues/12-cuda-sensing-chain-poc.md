# 12: R6——CUDA 传感链台架 POC（4×cuda_pointcloud_preprocessor → cuda concat → ground_segmentation_cuda）

**Status:** POC 实测完成（2026-11-06 凌晨）——**CPU 降耗 3.8×、GPU 5.7%→17.6%、吞吐不低于 CPU 链、四路 status=0 端到端正确**。数据见 e1-v8-lidar-chain-findings.md 的 L1 定版对照节。残留: ①输出语义逐字节对照; ②L2(加感知下游 cuda_blackboard 消费)验证; ③上车形态(全栈并发)评估。

**目标：** 验证 CUDA 拼接链在本车 4 雷达负载下的真实 CPU 收益与功能等价性，
替代 CPU 17 组件链（4×[crop×2→畸变→ring_outlier] + concatenate_data）。

## 硬前置（2026-11-05 全部清零）

- [x] **字段安全**：cuda concat 输出 XYZIRC 16B——`return_type`（双回波）保留；
      丢弃的 azimuth/elevation/distance/time_stamp 下游零消费
      （ray_ground_filter 的 ring 赋值上游已注释 node.cpp:116；time 只在
      concat 上游畸变校正用，不受影响）——本地源码核实
- [x] **negative 逐框裁剪**：`crop_box.negative[]` 向量参数 + CUDA kernel
      语义与 CPU CropBoxFilter 一致（common_kernels.cu:77）——本车每雷达
      2 个负框映射为 2 条数组项 negative=[true,true]
- [x] **三修复 patch 采集+验证**：`/home/nvidia/cuda_poc_patches/`，
      13157(CUDA 错误检查+num_points≤0 守卫)→13287(缓冲 4 倍过分配)→13318
      (per-topic 戳)为同文件连续提交链，`git apply --check` 按序全部干净通过
      （对本地 0.51 树）；依赖头 cuda_check_error.hpp 本地在位
- [x] 组件在位：cuda concat(0.45.0 起)+全节点(crop 数组/畸变/ring_outlier)+
      ground_segmentation_cuda 已编译；eqm5 感知侧 `use_cuda_ground_segmentation`
      开关已有 `/cuda` 接线

## POC 步骤（台架）

- [ ] 源树应用三 patch（按序）+ 重编 `autoware_cuda_pointcloud_preprocessor`
      （**带 Release**，AGENTS.md 规则）
- [ ] 编写独立 launch 变体（不动生产 overlay）：每雷达
      cuda_pointcloud_preprocessor（crop×2 negative + 畸变 + ring_outlier，
      GPU 出）→ cuda_concatenate_and_time_sync（复用现 concat 参数 yaml，
      同容器）→ 输出 remap 到 ground_segmentation_cuda 的 `/cuda` 输入
- [ ] **TF 防护必加**：0.51 在 TF 查不到时静默用单位阵（#13157 只加了错误
      检查未加 TF 防护）——POC 代码显式报错
- [ ] **参数镜像**：use_3d_distortion_correction 与 CPU 版行为差异需对照
      （默认 false，本车 CPU 链畸变=开）；twist/imu 输入同名化
- [ ] 同 bag 30min 对照：concat 丢帧率、全链 Hz、总 CPU 核数、关键进程
      CPU time、目标数一致性（报告 §11 验收标准）
- [ ] 任一不达标（CPU 不降/丢帧恶化/目标数漂移）→ 止损，回写本票

**回滚：** launch 变体独立文件 + patch 重编前 git stash（源树在 git 下）；
生产 overlay 未动即无回滚需求。

**Blocked by:** 台架窗口

## Comments

**2026-11-05 创建：** 硬前置来自优化报告 §5 与本轮只读核查。收益预期：未知
（上游唯一数字 10.26×/concat 7.83→0.70ms 出自 RTX 4060 笔记本，#9454）；
本车负载（190×340 双回波×4@10Hz≈83MB/s）与上游测试条件不同，以实测为准。
