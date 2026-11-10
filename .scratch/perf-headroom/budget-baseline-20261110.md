# 模块算力预算基线 v1(票23 计量层, 2026-11-10 台架)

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
