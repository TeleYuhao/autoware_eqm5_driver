# 02: 万集四路雷达合入独立多线程组件容器、默认裁剪冗余话题并补全进程内订阅门控

**What to build:** 将四路万集雷达默认启动编排收口进同一个独立的 `rclcpp_components` 多线程组件容器（与下游含 `cuda_blackboard` 的点云预处理容器保持进程隔离），各雷达维持各自绝对命名空间与 `vanjee_points` 到 `pointcloud_raw_ex` 的映射，预留启用 Agnocast 时切换对应容器执行器的参数入口，并保留最小依赖独立可执行节点作为显式启动兜底；在四份生产雷达参数中默认关闭 `pointcloud_raw` 与 `packets` 发布开关，使 ROS 图中仅保留下游消费的 `pointcloud_raw_ex`；补全所有点云与包发布路径的 `订阅门控`（同时检测跨进程 DDS 订阅数与容器内进程内订阅数）。

**Blocked by:** 01: 万集雷达 UDP 轮询收敛、并行停机、8 MB 缓冲对齐与逐包多余时钟消除

**Status:** ready-for-agent

- [x] 默认启动编排加载四路雷达组件进同一独立多线程容器，四路 `pointcloud_raw_ex` 话题命名空间正确且互不串扰，传参切回最小依赖独立节点时仍可正常拉起（已由 `test_vanjee_launch` 与本地实拉 `vanjee_eqm5_all.launch.xml` 验证；车机实车 Agnocast 容器执行器切换及 `tegrastats` 收益核验顺延至票 07）
- [x] 默认参数下 ROS 图中不再广告 `pointcloud_raw` 与 `vanjee_packets`，重开开关时 `订阅门控` 对跨进程 DDS 与容器内进程内订阅均准确放行（零订阅时不执行重组或包拷贝）
- [x] 离线回放模式（`launch_hw:=false`）下容器内四路包订阅可并发解码互不阻塞，且四路同时接收停机信号时容器可在单倍轮询窗口量级内干净退出
