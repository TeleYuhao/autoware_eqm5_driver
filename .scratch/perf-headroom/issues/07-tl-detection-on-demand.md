# 07: 红绿灯检测按需降速——远离路口时不再 15Hz 全速推理

**Status:** ready-for-agent（设计先行，改动在 Autoware 侧，需上车验证）

**问题（2026-11-05 配置实查）：** TL 链（fine detector batch6 + car/ped
双分类器）**无限频机制**，相机 15Hz 全速驱动三路推理；而红绿灯只在
接近路口时才有业务意义。`map_based_detector` 已有 `max_detection_range=200m`
判据（粗 ROI 阶段），等于"路口远近"信息现成。

**方案候选（按侵入度递增）：**
1. **配置级**：TL 相机触发帧率独立降档——**2026-11-05 GEACX1 手册 V1.3
   p54 判定硬件层不可行**：CPLD 多路触发"周期、脉宽均相同，仅每路偏移量
   可不同"——不能给 TL 相机单独设频。此路关闭，走方案 2/3
2. **launch 级**：fine detector/分类器节点加节流（如每 N 帧推理一次）——
   Autoware 无现成节流参数，需小改或包一层 throttle 节点
3. **逻辑级（正解）**：复用 map_based_detector 的 ROI 判据——200m 内无
   红绿灯 ROI 时降频（如 15Hz→2Hz），出现 ROI 立即恢复全速；逻辑改动在
   TL 识别链内部，上游 PR 候选

**Scope：**
- [x] 确认 SDK 分路触发率支持性——**已关闭：CPLD 硬件不支持分路独立频率**
      （GEACX1 手册 p54，2026-11-05）
- [ ] 与上游核对：universe 是否已有 TL 按需推理的现成机制/PR（避免重复造）
- [ ] 按结论实施 + 上车验证：路口通过全程灯色识别不漏、空载段 GPU 占用
      下降（tegrastats 票 01 数据对照）
- [ ] 收益预期：TL 三路推理占 GPU 越多，本票收益越大——依赖 01 实测量化

**Blocked by:** perf-headroom 01（tegrastats 实测数据定优先级）

## Comments

**2026-11-05 创建：** 来源——四问调查后用户追问"TL 按需启停做了没有"，
此前仅在分析中提及未落票，本票补记。与 perf-headroom 06（DLA 备忘）
互补：DLA 是"换算力"，本票是"省算力"。
