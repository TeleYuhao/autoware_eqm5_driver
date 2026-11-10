# 模块算力预算基线 v1(票23 计量层, 2026-11-10 台架)

## v2 增补(同日第六轮: 静态 TF 后检测链打通, 预算表补全)

**突破**: 台架加静态 map→base_link TF 后, 检测链全通。此前五轮
CenterPoint"零推理"的根因 = **0.53 CenterPoint 稠密化以 map 为世界系
(centerpoint_common.param.yaml densification_params.world_frame_id: map),
无 base_link↔map TF 时逐帧 "Fail to preprocess and skip to detect"**——
nsys 实证 260s 内 TRT kernel 数为 0。这同时解释 compare_map_filter 全丢、
OGM 全零(同一 TF 断裂的三个症状)。

### 检测链打通后的预算表(会话 meter_budget_20261110_203720)

| 模块 | hz | p50 | p95 | max | 判定 |
|---|---|---|---|---|---|
| **CenterPoint 推理** | 5.77Hz, 18.6 obj/帧 | **38.8ms** | **51.4ms** | 78.1ms | OK(但脉冲重) |
| 聚类(含真实目标) | — | 28.0 | 45.7 | 82.3 | OK |
| 地分(真实负载) | — | 9.7 | 37.5 | 63.1 | OK |
| OGM | 5.77Hz | 9.0 | 13.1 | 30.3 | OK |
| tracking 输出 | 9.81Hz, 25.8 obj/帧 | — | — | — | ✓ |
| detection/objects | 0 | — | — | — | 见遗留② |

### GR3D 三形态对照(同一台架, 唯一变量=检测链是否活)

| 形态 | GR3D avg | p95 | max |
|---|---|---|---|
| 传感链独立(L1) | 4~6% | <30% | ~30% |
| 裁剪全栈, 检测链断(TF 断) | 5.9~6.9% | 24~29% | 96~98% |
| **裁剪全栈, 检测链活(静态 TF)** | **18.3%** | **98%** | 99% |

**结论修正**: 此前"感知推理不是大头"的判断只在检测链断粮的前提下成立。
检测链活后, CenterPoint 推理脉冲(38.8ms/帧 × 5.77Hz)把 GPU p95 打到
98%——**推理脉冲型负载就是 0-99-0 的物理来源**, 用户担心的震荡与
CenterPoint 直接相关。INT8/DLA/降频治理的价值重估为"削脉冲峰值"。

### 遗留(升级为票据)

1. detection_by_tracker 节点在 0.53 eqm5 形态**从未加载**(检测合并输出
   detection/objects 恒零; tracking/objects 9.81Hz 为实际主输出)——疑似
   0.51→0.53 迁移缺口(同票20 TLR 缺口类), 待查上游接线
2. TLR 相机命名空间跨会话漂移(camera_02/04 ↔ camera6/7 两种都出现过),
   与 eqm5 实际相机名(camera_0N)存在错位风险——TLR 链路需专项核对
3. CUDA Blackboard producer 逐帧重注册告警("already exists. Deleting.
   It had 1 tickets left")——机制待查, 可能造成实例 ID 与消费竞态

- 数据源: sensor_logs/meter_budget_20261110_19{1424,2328,30,3623,4935} 五轮会话
- 形态: 裁剪全栈(传感+感知+TLR+地图+定位, 无规划/控制/API/RViz) + bag
  eqm5_20261104_160154 240s + tegrastats 1s
- 探针: eqm5_meter_probe.py(动态发现 debug/processing_time_ms, p50/p95/max)
- 结论时效: bag 源速率与授时状态固定本 bag; 实车形态(真位姿)出车批补全

## GR3D 总量(裁剪全栈, 五轮一致)

| 指标 | 值 |
|---|---|
| avg | **5.9~6.9%** |
| p95 | **24~29%** |
| max | 96~98%(加载期 TRT 引擎构建脉冲, 秒级) |
| RAM | 16~20GB / 62GB, SWAP <15MB |

**关键结论: 裁剪全栈稳态不震荡**——p95 只 24-29%, 98% 是加载期构建脉冲
与偶发尖刺。0-99-0 的"恒 99 平台"只出现在满载形态(票08: +定位规划持续
重载 + rviz×2 + Studio 桥)。治理第一杠杆 = 形态(票23 形态层), 不是量化。

## 模块时延预算表(processing_time, ms, 会话5 标准形态)

| 模块 | p50 | p95 | max | 100ms 预算 | 判定 |
|---|---|---|---|---|---|
| cuda_pointcloud_preprocessor ×4 | 1.2~2.9 | 3.4~4.3 | 5.7~12.4 | OK | 轻 |
| cuda_scan_ground_filter(地分) | 2.5 | 4.4 | 20.0 | OK | 轻 |
| concatenate(拼接) | 5.7 | **33.7** | 101.8 | OK(注意 p95) | 中 |
| voxel_grid_euclidean_cluster(聚类) | **21.8** | **31.2** | 49.9 | OK(最大单项) | 中 |
| compare_map_filter | 1.1 | 1.5 | 4.8 | OK* | *TF 断时早退, 偏乐观 |
| map_based_prediction | 0.1 | 0.2 | 0.7 | OK | 轻 |
| crop_box_filter(定位) | 3.4 | 4.2 | 14.1 | OK | 轻 |
| **CenterPoint 推理** | — | — | — | **待出车补全**(需真位姿) | — |
| **TLR 三模型** | — | — | — | **待出车补全** | — |
| **OGM** | — | — | — | **待出车补全** | — |

## 节奏(cyclic_time)发现——与"0-99-0"直接相关

- **cyclic p50 已超 100ms 节拍**(concat 138-152ms, 聚类 152ms, 地分
  151ms, 定位 crop 152ms): 节点循环被输入稀疏(bag 源 5.8-7.8Hz)与
  下游等待拉长——这是"突发-空闲"节奏的计量证据
- **cyclic p95 426-452ms**(带定位形态) vs 250-260ms(纯传感形态):
  定位链加入后循环毛刺显著增大——定位重试(未初始化)+CUDA 节点争抢
  是节奏恶化的量化因子
- 处理时延(processing)全链 OK 但节奏(cyclic)不齐 → **负载可控问题
  本质是节奏对齐问题**, 不是算力总量问题

## 过程修复(计量副产品, 全部落库)

1. l1_live_ab.sh tegrastats 容器内跑→失效, 改宿主机直跑(两次实车 GPU
   数据全空的根因)
2. 地分 CUDA 池 256MB→192MB: 加载期与 centerpoint/TLR TRT 构建峰值
   撞车 OOM(票20 预判候选提前落地, 票20 分析背书 6MB/帧)
3. meter_budget.sh 标准台架形态收敛(四轮): localization 开 + vehicle_
   interface 关 + use_sim_time:=true + bag --clock + 合成初始位姿
4. eqm5_meter_probe.py 计量探针入库(tools/, 计数 bug 已修)

## 遗留(出车批补全)

- CenterPoint/TLR/OGM 时延: 无头台架 NDT 需真位姿收敛(bag 起始位姿≠
  地图原点, 合成零位姿被 NDT 拒收/错对齐); 出车有真位姿, 探针直接挂
- nsys GR3D kernel→模型归因: 需 nsys 入容器(bind-mount 方案待做)
- cyclic 对齐治理: 输入稀疏期的等待策略(丢帧/降频)属形态层
