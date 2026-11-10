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

## 2026-11-10 四项排查增补(会话 meter_budget_203720 静态证据 + 主机检查)

**① 无用负载(TLR 死重, 比"debug 开关"更大的发现)**: TLR 整链挂在
camera6/camera7(eqm5 无此相机, 实际话题 camera_0N)——8 节点全空闲:
2×decompressor + 2×fine_detector(TRT 引擎已载) + 4×classifier(TRT) +
2×roi_visualizer。这解释了全部台架会话 traffic_signals=0。入口的
[camera_01] 参数未传入 component_traffic_light include(只传 3 个 arg),
组件侧无 camera_namespaces arg——命名空间来源待查(缺口②深化)。
其余 debug 项: analytics_publisher / lanelet2_map_visualizer /
euclidean_cluster 的 debug/clusters 发布; 无默认 rosbag 录制。

**② 重复节点: 干净**。仅 CUDA 链(preprocessor×4/cuda_concat/cuda_ground_seg),
无 CPU 双胞胎; 定位链 3 个 CPU 滤波是 NDT 输入所需, 非重复。

**③ GPU→CPU 拷贝: 无 viz-only**。compatible 路径消费方 = OGM +
voxel_grid_downsample_filter(真实 CPU 消费者, 必要); concat 仅启动期
1 次 fallback beat。车上风险已含"观测端≤1"纪律(Studio 桥订阅点云=全量拷贝)。

**④ 瓶颈/降频**:
- 降频排除: MAXN 模式, 12 核恒 @2201MHz 满频, gpu@37.6°C / cpu@45°C
  远离热阈(GR3D 94-98% 高峰期实测)
- **CUDA 同步真问题(新增缺口④)**: centerpoint 的 blackboard 订阅未传
  user_stream → 每 callback 后全进程同步(告警原文在 stack.log,
  "process-wide synchronization") → 同容器 CUDA 节点被逐帧串行化,
  疑为 cyclic p95 450ms 的重要贡献者; 修复 = CudaBlackboardSubscriber
  构造传 stream(上游接口已有, 代码级改动)

## 四项排查后的行动排序(优化批)

1. 票25② TLR: 修 namespace 或暂关 use_traffic_light_recognition(最大死重)
2. 缺口④ user_stream 修复(代码级 + 台架 A/B cyclic p95)
3. debug 关闭包(roi_visualizer/analytics_publisher/map_visualizer)
4. 无需动: 重复节点/GPU→CPU/降频

## 2026-11-10 P3 修复会话终账(TLR 命名空间+模式+两层余闸)

- ✅ 已修: 上游 fine/whole_image 两 launcher 硬编码 camera6/7 → camera_01
  (launcher 树源+install 已同步; 装载验证 20 节点 0 异常, TLR 节点全部
  camera_01 命名空间)
- ✅ 模式定版: whole_image_detection(yolox 整图)——nav_map_v1 红绿灯
  元素 grep=0, fine/地图驱动恒零; 入口已加
  traffic_light_recognition/high_accuracy_detection_type arg
- ⚠️ 余闸①(1 行): TLR 解压器订阅 image_raw/compressed, 本车发布
  image/compressed——话题名错位(compressed 9.37Hz 实测在流,
  image_raw=0 实测无人发)。修法: detector launcher 解压器 remap 按
  车定制
- ⚠️ 余闸②(制图侧): 地图无红绿灯元素, 0.53 selector 按 expect ROIs
  地图门控 → 端到端 traffic_signals 恒零, 与软件无关
- 出车形态: 维持 use_traffic_light_recognition=false(避免死重);
  两闸清除后翻 true
