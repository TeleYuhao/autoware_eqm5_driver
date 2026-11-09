# 驱动入 Autoware 容器 + agnocast 零拷贝传输

## 背景与决策

单机架构下相机 raw 直喂的传输成本（DDS 税 33%/核，票 08 微基准；190~430MB/s
搬运）成为相机链 CPU 的主要组成，且 GPU 化转换（B 档）的收益被 DDS 边界截断。
2026-11-08 决定分三步走：

1. **驱动统一进 Autoware 容器**（privileged + /dev 直通，lidar/radar/INS 已在，
   相机与 CAN 随后）——统一 env/SHM 域，消除跨容器退化风险；
2. **agnocast 零拷贝传输业务集成**：车端 autoware.universe 已升 **0.53**、
   agnocast 全量可用——票 08 的"半套支持"死锁（传感侧发布方缺失）与票 14 的
   TF-miss 缺陷（修复进 0.52+）两个阻塞同时解除；
3. **相机 GPU 转换搭车**（NPP/VIC，仅 ~0.2 核）——排在 agnocast 端到端打通
   之后，复用票 12 的双链对照验收方法论。

相机侧工程件已备：`eqm5_camera` 的 DDS/agnocast 双路径发布器（编译期
`EQM5_AGNOCAST` 门控 + 运行期 `ENABLE_AGNOCAST` 逐节点选择，camera_info 恒走
DDS），agnocast 触点隔离在 `src/eqm5_camera/src/agnocast_transport.hpp` 单文件；容器透传清单
与车测卡见 `src/eqm5_camera/docs/容器化与agnocast车测指南.md`。

## 被拒绝的替代方案

- **维持跨容器 DDS**：SHM 配置对齐可修，但 agnocast/eBPF 对容器边界敏感，
  业务集成迟早要求同容器；且票 08 的 DDS 税实测说明传输层是比转换更大的成本。
- **只做驱动侧 GPU 转换（不动传输）**：0.2 核收益 + CUDA 依赖进传感器驱动的
  故障面扩大，在 agnocast 打通前是负优化（本 ADR 拒绝，留作第 3 步搭车项）。

## 后果（有意接受的变化）

- **故障域合并**：驱动随容器生命周期，需要按组件重启策略/看门狗兜底；
  相机 vendor SDK 的野性代码（reset_power/i2c/sysfs）进容器前需透传验证。
- **构建矩阵 +1**：`EQM5_AGNOCAST` 门控引入 DDS/agnocast 两种二进制形态；
  票 08 的"门控/导出变化不触发下游重新 configure"坑要求改开关必须清 cmake 缓存。
- **wrapper API 两处签名以车端为准**（本机无 autoware_core checkout）：核对
  清单内嵌在 `agnocast_transport.hpp` 与车测指南 §6。
- **tegrastats 资源留档**仍随 start_all_sensors.sh 退役而缺位（ADR-0001 已记），
  如需恢复做成独立单元，不回填 bash。
