# 02: 感知公共降采样 voxel 0.05m 调整（决策待实测数据）

**Status:** needs-info（前置：01 的 tegrastats 实测数据）

**背景（2026-11-05 配置实查）：** 4×Vanjee Dual 回波全量进
`CudaVoxelGridDownsampleFilter`，voxel_size=0.05m（默认值，未被覆写）。
这是排查出的最大算力杠杆，但直接决定障碍物分割空间分辨率。

**用户决策（2026-11-05）：先不动，等 tegrastats 实测再定。**

**候选方案（拿到数据后选）：**
- 0.075m：点数约降 2-4 倍，分辨率损失较小（折中）
- 0.1m：点数降一个量级，算力大头回收，小目标分辨力下降
- 保持 0.05：若实测证明瓶颈在别处（如 DDS/解压），不动

**Scope：**
- [ ] 等 01 数据：确认 GPU/CPU 哪边饱和、pointcloud 链占比
- [ ] 按数据选 voxel 值，改 eqm5 overlay `tier4_perception_component.launch.xml`
- [ ] 上车验证 obstacle_segmentation 掉率告警消失、检测 recall 无肉眼退化

**Blocked by:** 01（tegrastats 实测）

## Comments

**2026-11-05 创建。** 参数位置（仓外）：`/home/nvidia/autoware_eqm5/eqm5_description/
src/autoware_launch/autoware_launch/launch/components/tier4_perception_component.launch.xml`
（生效路径经 autoware_launch overlay）。
