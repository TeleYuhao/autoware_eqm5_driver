# 11: R0——修复 4 包 Release 缺失（-O0 生产包重编）

**Status:** done（2026-11-05 重编完成，收益测量待台架基线 E1）

**问题（优化报告 §2.2）：** agnocast 业务集成回滚重编时漏 `--cmake-args
-DCMAKE_BUILD_TYPE=Release`，4 个生产包以 -O0（无优化标志）运行：
cuda_pointcloud_preprocessor / shape_estimation / detected_object_feature_remover /
raindrop_cluster_filter（全工作区 467 包 Release vs 11 包空的孤立名单，精确吻合
回滚集）。

**执行（2026-11-05 授权后，容器 autoware-eqm5）：**
```
colcon build --packages-select autoware_cuda_pointcloud_preprocessor
  autoware_shape_estimation autoware_detected_object_feature_remover
  autoware_raindrop_cluster_filter --cmake-args -DCMAKE_BUILD_TYPE=Release
```
- [x] 4 包 3min59s 全部 finished，COLEXIT=0，stderr 0 error/fatal
- [x] 构建类型验证：4 包 CMakeCache 全部 = Release
- [x] agnocast 符号防渗漏：4 包 .so nm -D agnocast 符号 = 0（DDS 行为与
      回滚态一致，未引入新行为）
- [x] 链接面：rclcpp ✓；CUDA 链接在插件主库 libcuda_pointcloud_preprocessor.so
      （CUDA=2，组件壳库不含属正常结构）
- [x] install 为 --symlink-install 软链工作区，build 侧新产物（21:03）即时生效
- [ ] **收益量化待 E1 基线**：perf_probe + 进程 CPU time 前后对照（本票只保
      "恢复优化"这一事实，幅度不预设）

**回滚：** 同命令去掉 `--cmake-args ...Release` 重编即回到原 -O0 态（colcon
重编幂等，无需备份产物）。

**Blocked by:** 无（剩余项依赖台架窗口）

## Comments

**2026-11-05 完成并记录。** 教训入 AGENTS.md 候选：autoware 工作区重编单包时
必须带 `--cmake-args -DCMAKE_BUILD_TYPE=Release`（colcon 默认空 = -O0）——
待下次 AGENTS.md 变更窗口一并写入。
