# 16: Universe 0.53.2 升级执行（路径 B）——GPU 迁移正确性绑定项

**Status:** in_progress（源码树同步完成，全量 Release 重建运行中）

**来源：** 票 14 终局判定"修复 = 0.53 升级一并解决"+ 用户拍板
"直接按B来不久好了"（#13134 手工适配 1-2 天 vs 0.53 升级，选 B）。

## 目标版本集（be81ec4 meta 钉选, 0.53.2 时代权威）

| 仓库 | 目标 | 执行结果 |
|---|---|---|
| autoware_universe | 0.53.2 (`62a5739d4`) | ✓ checkout, 树干净 |
| autoware_core | 1.10.0 | ✓ |
| autoware_launch | 0.53.0 | ✓ + **enable_2d_detection=true 补丁重放**（新路径 autoware_universe_launch/autoware_perception_launch/.../camera_lidar_detector.launch.xml, 1 行 sed）|
| agnocast | 2.4.1 (`a6034b52`) | ✓ 新克隆（tier4 与 autowarefoundation 镜像同 SHA）；kmod 对 TZTEK 5.15.148-tegra **试编译干净**（vermagic 匹配）|
| autoware_cuda | 1.0.0 | ✓ 新克隆（0.53 新增 cuda 基座包）|
| cuda_blackboard | 0.5.0 | ✓（0.3.0 升版）|
| tier4_autoware_msgs | 1.0.0-alpha | ✓（v0.57.0 → 1.0.0 大整合，改名风险见下）|
| msgs/adapi/internal/cmake/utils/lanelet2/rviz/system_designer | 1.13.0/1.9.2/1.16.0/1.4.0/1.11.0/1.3.0/0.6.0/v0.4.2 | ✓ |
| bevdet_vendor 0.2.1 / managed_transform_buffer 0.3.0 / negotiated(同SHA) | | ✓ |
| nebula v1.2.0 / sync_tooling_msgs v0.2.11 | | ✓ |
| transport_drivers / ros2_socketcan / sensor_component_description | (原钉) | ✓ 无需动 |
| autoware_simple_planning_simulator 1.1.0 | **跳过**（sim-only，eqm5 不用）|

## 关键代码级验证（票 14 前提坐实）

0.53.2 cuda_pointcloud_preprocessor：
- `lookupTransformToBase()`：传感器系→base_link 显式 TF 查询，失败返回
  nullopt + WARN（**无静默单位阵**）
- `transformPointsLaunch()` 变换级**无条件先于裁剪框执行**（0.51 缺的
  正是 distortion-off 下的这个静态变换级）
- 裁剪框作用于变换后点 → base_link 语义恢复正确

## 网络与工程注意事项（接管者必读）

1. **GitHub 直连不通**：子仓 remote 原为直连 github.com（ls-remote 60s
   超时）；全部 fetch remote 已切 `gh-proxy.org` 镜像（push 保留原址）。
   四目标 tag 镜像可达性已逐一验证。
2. **root 属主仓**：agnocast 旧检出与 build/install 为容器 root 所建；
   借容器 root `chown 1000:1000` 修复（宿主 sudo 无密码不可用）。
3. **备份**：0.51 install → `/home/nvidia/autoware/install-051-backup`
   （秒级回滚：mv 回来）；universe 4 补丁 diff + launch 2d 补丁 →
   `/home/nvidia/upgrade_053_backup/`。
4. **备份目录勿留 src 树内**：agnocast-2.3.3.bak 曾致 colcon 包名重复
   4 秒退，已移 `/home/nvidia/upgrade_053_backup/`。
5. **kmod 升级需 sudo**（dkms/内核头在宿主）：脚本
   `/home/nvidia/rebuild_agnocast_kmod_241.sh`（rmmod 旧 → dkms 2.3.3
   remove → 2.4.1 add/build/install → modprobe 验证），**待用户执行**。
   注意：旧 kmod 未升完前，agnocast 运行时（L1 双链回放）不可测。

## 构建状态

- 命令：容器内 `colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release`
  （AGENTS.md Release 规则；492 包全量，预期 6-10h）
- 日志：`/home/autoware/build_053.log`（BUILD_EXIT 行为完成标志）
- 期间 CPU 满载：**勿跑回放/测量**；foxglove bridge（/opt 系统包）
  不受影响但建议回归通过后再日常使用

## 待办（升级完成后顺序执行）

1. eqm5_description + eqm5_driver 工作区重编（tier4_autoware_msgs
   1.0.0-alpha / autoware_msgs 1.13 改名影响面：eqm5_vehicle_interface
   依赖 Autoware 消息层，编译错误逐个适配）
2. 用户 sudo 跑 kmod 脚本 → agnocast 运行时恢复
3. L1 回放回归（对照 CPU 链 0.945 核基线 + concat Hz）
4. 双链对照（CUDA 链正确性——票 14 变换级修复的实测判定）
5. 票 12 语义对照恢复（此前因票 14 残缺输出而撤销）

## Blocked by: 构建 + 用户 sudo（kmod）
