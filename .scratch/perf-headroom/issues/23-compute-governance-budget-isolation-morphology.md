# 票 23: 模块算力可控治理——计量/隔离/形态三层(计量先行)

- created: 2026-11-10
- status: 计量层已启动(用户选定), 隔离/形态层出车批后
- labels: ready-for-agent

## 目标(用户原话翻译)

每个模块的算力可控, 不允许全栈合体后 GR3D 0-99-0 震荡/秒级 99% 平台。
验收: 全栈+单观测端长跑, GR3D 稳态方差进阈值, 各模块 processing_time
p95 不超预算。

## 已知事实(票08/票02 + 2026-11-10 盘点)

- 满载形态(驱动+全栈+rviz×2+Studio桥+探针) GR3D 后段恒 99%, CPU 12 核
  超容, 内存 23→30GB(+7GB 泄漏候选)——票08
- 感知全开(含 CenterPoint NN)但关 localization/planning/api → GR3D
  0-29% 均值 ~7%——票02 裁剪实验; 99% 大头是定位+规划链+观测端
- 全栈 NN 推理现状 = TensorRT FP16(票22); trt_precision 支持 int8;
  DLA 参数 dla_core_id 现成(零精度风险隔离路径)
- nsys 2024.2.2 宿主机可用; 各节点 debug/processing_time 话题内置
- 实车 tegrastats 采集已修复(l1_live_ab.sh 原在容器跑→失效, 改宿主直跑)

## 三层结构

1. **计量层(2026-11-10 完成 v2, 六轮台架 + nsys 归因)**
   - [x] 模块时延预算表 v2 → `perf-headroom/budget-baseline-20261110.md`
     (**CenterPoint 真值到手**: 5.77Hz 18.6obj/帧, 推理 p50 38.8ms p95 51.4ms;
     静态 TF 打通检测链, OGM/tracking 全通)
   - [x] nsys 归因: trace 260s, GPU kernel 总 10.7s(检测链断粮态下传感链
     独占; TRT kernel=0 实证)——**由此揪出 CenterPoint 零推理根因**
     (map 世界系稠密化依赖 base_link↔map TF); nsu 入容器方案 =
     docker cp 整目录(docker cp 复用可行, 无需重启容器)
   - **最重要发现**: 检测链活后 GR3D avg 18.3% / p95 98%——CenterPoint
     推理脉冲是 0-99-0 的物理来源; 治理 = 削脉冲(票22 INT8 路线 + 形态层)
   - 新缺口立票25(detection_by_tracker 缺载 / TLR 命名空间漂移 /
     blackboard producer 重注册)
   - 计量副产品(已落库): tegrastats 采集修复、地分池 256→192MB、
     meter_budget.sh 标准形态、eqm5_meter_probe.py 入库
2. **隔离层(出车批后台架 A/B)**
   - [ ] yolox/TLR 族 DLA 下放(dla_core_id)——硬件级隔离出 GR3D
   - [ ] CPU 分组绑核(驱动/感知/定位规划核段)
   - [ ] INT8(压总量, 排最后, 凭票22 research 定路线)
3. **形态层(出车执行卡落地)**
   - [ ] 三 profile: 行驶态(全栈无观测端)/观测态(裁剪定位规划+≤1观测端,
         票02 实证 0-29%)/调试态(仅台架)
   - [ ] 票07 TLR 按需检测(削脉冲源头)
   - [ ] 丢帧优先于排队 + concat 收紧(实车授时后)

## 与其他票的关系

- 票22(INT8/DLA 决策): 本票隔离层的输入
- 票07(TLR on-demand): 本票形态层组件
- 票08(容量结论): 本票形态层依据

## 验收

- [ ] 预算表落盘(.scratch/perf-headroom/budget/ 或同目录)
- [ ] nsys 归因结论进票据
- [ ] 出车批后逐层 A/B(bench_fullstack_053), GR3D 震荡消失为准
