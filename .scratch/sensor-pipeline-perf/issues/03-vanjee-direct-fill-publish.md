# 03: 消除万集 vanjee_points 发布路径双重整云拷贝

**What to build:** 重构万集驱动的点云发布器抽象，使 `vanjee_points`（重映射为 `pointcloud_raw_ex`）不再先外部转换为完整消息再整云复制进发送载体，改为由发布器按传输路径直接分配 DDS `unique_ptr` 或借用 Agnocast 共享内存消息，由调用方将点云数据直接填充至目标消息字节区后移动发布。

**Blocked by:** 02: 万集四路雷达合入独立多线程组件容器、默认裁剪冗余话题并补全进程内订阅门控

**Status:** ready-for-agent

- [x] 通过本地回环注入真实 MSOP 夹具报文验证：DDS 路径通过单次消息分配直接填充并移动发布，下游收到的 `PointCloud2` 头字段、点布局与逐点字节内容与改前逐字节一致（已由 `PointCloudPublisherDirectFillMatchesReferenceAndGatesEmptySub` 与 `DirectFillLoopbackWrapperMatchesReferenceAndGatesZeroSubscribers` 验证）
- [x] 在启用 `EQM5_AGNOCAST` 的编译形态与未启用形态下均可干净通过编译与现有全部万集单元测试，且零订阅时 `订阅门控` 仍拦截消息分配与填充（`x86_64` 开发机已完成默认 DDS `colcon build` + 全量 51 项万集测试及基于模拟 `autoware/agnocast_wrapper/publisher.hpp` 桩头的 `-DEQM5_AGNOCAST_ENABLED=1` `g++-11 -fsyntax-only -Wall -Wextra` 守卫；本机缺少 `autoware_agnocast_wrapper`，真实 Orin 容器 `EQM5_AGNOCAST=ON` 编译与实机运行顺延至票 07）
