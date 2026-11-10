# 票 22: 感知推理 INT8/DLA 切换评估 + 感知配置调优批(决策票)

- created: 2026-11-10
- status: 立票待研究(用户决策: 出车批优先, 优化批后置)
- labels: ready-for-agent

## 背景

用户问: 是否切 INT8 省算力 + 感知配置能否再调优。票08 实测 GR3D 后段
恒定 99%(感知推理+定位规划叠加), GPU 是瓶颈——省算力目标真实。

## 机器取证(2026-11-10, 全部实测)

- 全栈 NN 推理现状 = TensorRT FP16(全 active param 显式 + 引擎/onnx
  尺寸比 0.52~0.61 双证), 无 INT8 在用
- trt_precision 值域 = {fp32, fp16, int8, strongly-typed}
  (autoware_cuda/autoware_tensorrt_common utils.hpp:43)——CenterPoint/
  yolox/TLR 全模型机械上支持 int8, 改 param 即切
- yolox 族 EntropyV2 INT8 校准表已在, 但文件名带 T4(T4 卡校准),
  迁 Orin 有动态范围偏差风险; 稳妥路径 = 用本机 bag 重新校准
- DLA 卸载替代路: tensorrt_yolox 的 dla_core_id 参数现成(-1=关),
  Orin AGX 有 2×DLA 核, 零量化精度风险
- CenterPoint INT8 点云量化敏感(业界惯例 FP16), 切换需重点验证

## 时序决议(2026-11-10 用户选定)

1. 出车批优先(AGENTS.md: 一次出车只验一个变更)
2. 优化批顺序(出车批后): 票07 TLR on-demand → concat 收紧 0.05/0.2
   (随实车授时) → 地分池 256→192MB → INT8/DLA(凭 research 数据定路线)
3. 零风险准备现在做: /research 查证(输出
   `.scratch/perf-headroom/research/int8-dla-orin.md`)

## 研究问题(交 /research)

- YOLOX-s 960×960 与 CenterPoint 级点云模型在 AGX Orin 上
  INT8 vs FP16 vs DLA 的推理时延/精度公开数据
- T4 校准表跨架构复用的有效性证据
- DLA 对 YOLOX 类模型的算子覆盖率与回退行为
- Autoware 社区对感知 INT8 的既有实践

## 验收

- [x] research 文档落盘并给结论(2026-11-10,
  `perf-headroom/research/int8-dla-orin.md`)
- [ ] 出车批完成后按决议顺序开优化批, 每项台架 A/B(bench_fullstack_053)
- [ ] INT8/DLA 路线决策: 精度 A/B + 时延数字进票据后定

## research 核心结论(2026-11-10, 置信度分级见文档)

- **"T4 表直切"是伪命题**: eqm5 两个 yolox param 均配 clip_value: 6.0,
  切 int8 走手工显式范围路径, 校准表实际不生效; 且 TRT 8.5→10.3 跨版本
  官方不保证表可移植。风险重心 = clip 路径精度 A/B
- **DLA 本轮否决**(降延迟目的): Orin DLA-FP16 官方自认延迟差(FP16 卷积
  最高 2× 慢于 Xavier); YOLOX-x 实测 GPU INT8 4.8ms → DLA 23.9ms(5×,
  fallback 搬运); 另有 DLA 结果错误案例。DLA 只适合"腾 GPU/功耗"目标
- **CenterPoint 维持 FP16**: 代码无 calibrator(int8 是空 flag); 官方实测
  INT8 仅省 ~10.8%, 稀疏卷积骨干占 56% 不可量化
- **yolox 粗检 INT8 = 首选路线**(上游默认即 int8+clip6.0; PR #3430 实证
  EntropyV2 对 YOLOX 掉点, MinMax 才是推荐校准器)
- TLR 维持 FP16, 或先 trtexec 单引擎 A/B 再定; 其 DLA 入口需 1 行代码补传参
