# 票 25: 0.53 检测链三缺口——detection_by_tracker 缺载 / TLR 命名空间漂移 / CUDA Blackboard producer 逐帧重注册

- created: 2026-11-10
- status: 立票(计量台架发现, 证据充分, 待查上游接线)
- labels: ready-for-agent

## 发现途径

票23 计量台架第六轮(静态 TF 打通检测链)后的三个残留异常, 均有日志/图
API 实证。

## 缺口① detection/objects 恒零 —— 已重新定性(2026-11-10 文档+源码核实)

- **原判断"迁移缺口"不成立, 上游设计如此**: 0.53 纯激光链
  (object_recognition_lidar.launch.xml:39)的 `/detection/objects` 是
  multi_object_tracker 的合并输出, 由 `tracker_publish_merged_objects`
  控制, **上游默认 false, fork 同为 false** —— detection/objects=0 是
  默认行为; detection_by_tracker 只存在于 camera_lidar_radar_serial
  (串行融合)变体, 纯激光链本就不含
- 行动改为: 若下游(planning/评估)需要 detection/objects, 在入口把
  tracker_publish_merged_objects 传 true(一行); 否则维持, 消费
  tracking/objects 即可

## 缺口② TLR 相机命名空间跨会话漂移

- 同一 meter_budget.sh, 不同会话加载出 camera_02/04 与 camera6/7 两套
  TLR 拓扑(graph API 实证)
- eqm5 实际相机话题口径 = camera_01..07(下划线); camera6/7 无上游数据
  → 该形态下 TLR fine_detector 永远收不到图
- entry 的 traffic_light_recognition/camera_namespaces=[camera_01] 与两套
  实际加载均不符——component_traffic_light.launch.xml 的命名空间解析
  需专项核对

## 缺口③ CUDA Blackboard producer 逐帧重注册

- stack.log 逐帧刷: `Producer .../pointcloud/cuda/_cuda_pointcloud already
  exists. Deleting. It had 1 tickets left`
- 机制待查(producer 每帧重注册?)——若实例 ID 在发布与消费间隙失效,
  可能造成 centerpoint 间歇性丢帧; 台架未见功能损害, 但属告警噪音+
  竞态风险

## 关联事实(已修, 见 budget-baseline v2)

- CenterPoint 零推理根因 = map 世界系稠密化依赖 base_link↔map TF, 台架
  已用静态 TF 打通; 实车有真位姿不受影响
- 检测链活后 GR3D avg 18.3% / p95 98%——推理脉冲为 0-99-0 物理来源

## 验收

- [x] 缺口①: 已核实为上游默认行为(tracker_publish_merged_objects=false),
      非缺口; 需要时入口一行打开
- [ ] 缺口②: 固化 TLR 命名空间解析口径, 加载后与 camera_0N 话题对账
- [ ] 缺口③: producer 重注册机制定位(源码级), 评估竞态影响
