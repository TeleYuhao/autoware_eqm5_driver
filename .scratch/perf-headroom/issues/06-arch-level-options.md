# 06: 架构级优化方向备忘——agnocast / DLA / raw 链路终局

**Status:** ready-for-agent（仅记录，无近期动作；依赖实测与上车验证）

**三个候选方向（2026-11-05 调查汇总，均未排期）：**
1. **agnocast / zero-copy**：`use_intra_process=false` 是因 concat 5.7MB
   大消息与 cuda_blackboard 兼容订阅静默断流被迫关闭——62MB/s 点云走全
   序列化。启用 agnocast（容器 ENABLE_AGNOCAST 空）或上游修复兼容后，
   是最大架构级收益。依赖：上游兼容修复验证 + agnocast 环境搭建。
2. **DLA**：yolox/TL `dla_core_id=-1` 未用。Orin DLA 可挪 TL 分类器
   （mobilenetv2 batch6）给 GPU 让路。依赖：模型 DLA 兼容性验证。
3. **raw 发布链路终局**：camera_drive raw 链路（rgb8 直喂）上车验证通过后，
   `eqm5_camera_decompress.launch.py` 5 实例整体下岗（省 ~1 核 CPU JPEG
   解压）。依赖：真出图验证票（既有待办）。

**Scope：**
- [ ] 各自的前置依赖闭环后单独立票实施

**Blocked by:** 各自前置（见上）

## Comments

**2026-11-05 创建。** 本票是方向备忘，防止调查结论散失；不动手。
