# 02: 感知公共降采样 voxel 0.05m 调整（决策待实测数据）

**Status:** needs-info（前置：01 的 tegrastats 实测数据）

**背景（2026-11-05 配置实查）：** 4×Vanjee Dual 回波全量进
`CudaVoxelGridDownsampleFilter`，voxel_size=0.05m（默认值，未被覆写）。
这是排查出的最大算力杠杆，但直接决定障碍物分割空间分辨率。

**用户决策（2026-11-05 晚，更新）：直接上 0.1。** 依据——E1 基线
（e1-baseline-results-20261105.md）证实 12 核饱和 + 0.05 的有效分辨率是
假象（丢批/饥饿下检测看到断续点云）；0.1 一参三收益（CPU 点数↓8×、
DDS 大消息 5.7MB→~0.7MB、饱和缓解丢批消失）。**护栏**：上车 A/B 对照
目标数 + 小目标抽查，退化明显回 0.075（参数一行）。受控复现环境
（同 bag 同方法）先行验证后再上车。

**候选方案（拿到数据后选）：**
- 0.075m：点数约降 2-4 倍，分辨率损失较小（折中）
- 0.1m：点数降一个量级，算力大头回收，小目标分辨力下降
- 保持 0.05：若实测证明瓶颈在别处（如 DDS/解压），不动

**Scope：**
- [x] 等 01/E1 数据：确认饱和——**12 核 94-100%、GPU 5% 闲置**
      （e1-baseline-results-20261105.md）
- [ ] 定位 voxel_size 0.05 的生效来源（CUDA voxel 节点默认值，overlay
      未覆写）→ 在 eqm5 overlay 加 0.1 覆写
- [ ] 台架受控复现 A/B（同 bag）：雷达链 0→? 丢批、CPU 饱和度对照
- [ ] 上车验证 obstacle_segmentation 掉率告警消失、检测 recall 无肉眼退化
      （小目标抽查：锥桶/远距行人）

**Blocked by:** 无（受控 A/B 可立即做；上车项随明日批次）

## Comments

**2026-11-05 创建。** 参数位置（仓外）：`/home/nvidia/autoware_eqm5/eqm5_description/
src/autoware_launch/autoware_launch/launch/components/tier4_perception_component.launch.xml`
（生效路径经 autoware_launch overlay）。
