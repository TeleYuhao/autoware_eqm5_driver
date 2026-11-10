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

1. **计量层(2026-11-10 完成 v1, 五轮台架)**
   - [x] 模块时延预算表 → `perf-headroom/budget-baseline-20261110.md`
     (传感/地分/拼接/聚类/预测/定位裁剪全量 p50/p95; CenterPoint/TLR/OGM
     待出车真位姿补全; 裁剪全栈 GR3D avg 5.9-6.9% p95 24-29% 稳态不震荡)
   - [ ] nsys 全栈 trace(需 nsys 入容器, bind-mount 方案待做)
   - 计量副产品(已落库): tegrastats 采集修复(l1_live_ab.sh)、地分池
     256→192MB(票20 候选提前落地, 加载期 OOM 实证)、meter_budget.sh
     标准形态收敛、eqm5_meter_probe.py 入库
   - **核心发现**: 处理时延全链 OK, 但 cyclic(节奏)p50 已超 100ms 节拍、
     p95 426-452ms(带定位)——负载可控问题本质是**节奏对齐问题**,
     不是算力总量问题; 0-99-0 治理第一杠杆 = 形态层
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
