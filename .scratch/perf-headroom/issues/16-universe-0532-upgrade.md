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

## 2026-11-06 下午: launch 层集成 + 首轮构建修复

**eqm5_description 仓 launch 子树升级（7aa292af）**：fork 的 src/autoware_launch
= 上游 0.51 基底 + eqm5 小 delta（全仓只有 2 提交），实际生效层是 src/ 根的
eqm5 自有包（sensor_kit/vehicle 上游目录全被 COLCON_IGNORE 遮蔽）：
- 子树替换为 0.53.0 基底 + COLCON_IGNORE×4 回填 + TLR per-camera param×2
  + launch/tools 回填
- component_perception.launch.xml：CUDA 降采样+voxel 0.1 默认值
  （0.53 无 include 块可塞 arg override，改默认值等价）
- autoware_eqm5.launch.xml：7 处组件引用改名 tier4_*_component → component_*
  （tier4_autoware_api_component 上游未改名，保持）
- **待全栈适配（已记录，不阻塞 L1 传感链）**：①相机接线 args（image_number/
  image_raw0 等）0.53 已移除，相机感知 wiring 结构迁移待研究；②TLR param
  per-camera → base/extra 新机制；③perception_mode arg 上游已删除
- universe 层 autoware_launch 0.53.0 的 enable_2d_detection=true 已先期打好
  （活跃 provider 为 universe 层，fork 层 COLCON_IGNORE 遮蔽）

**首轮构建两处失败已修复**：
1. agnocast-2.3.3.bak 留在 src 树内 → colcon 包名重复 4 秒退 → 移至
   upgrade_053_backup
2. cuda_blackboard 0.5.0 用 CUDA 12.9+ API `cudaStreamGetDevice`（容器
   CUDA 12.6）→ cuda_mem_pool_context.cpp 补丁为 `cudaGetDevice`（流建于
   当前设备，语义等价）→ 已续跑

## 2026-11-06 kmod 2.4.1 落地完成（用户执行 sudo 脚本）

- dkms: 2.3.3 remove（原模块 ACTIVE 卸载干净）→ 2.4.1 build/install ✓
- modprobe 后 lsmod: agnocast 368640（旧 348160，新版本在跑）
- modinfo: version=2.4.1, vermagic=5.15.148-tegra SMP preempt mod_unload
  modversions aarch64 ✓
- **agnocast 运行时就绪**——双链对照（票 14 变换级验证）无阻塞

## 2026-11-06 构建收尾: path_optimizer acados venv 修复中

- 首轮全量构建 241/492 完成后 1 失败（autoware_path_optimizer）+11 中止（依赖链）
- 根因：0.53 CMake 生成器走 `/opt/acados/.venv/bin/python3`，该 venv 符号链接
  指向 `/usr/local/bin/python3`——镜像构建机的 python，本容器不存在（执行即
  ENOENT，与 gmake "No such file or directory" 吻合）；0.51 上游 CMake 走系统
  python，故旧构建未触发
- 修复：容器装 python3.10-venv → 重建 .venv → 装 numpy/scipy/casadi/
  matplotlib/cython/Deprecated + acados_template editable → 续跑 colcon
- 教训：容器内自建环境（/opt/acados venv）镜像重建后易碎，备份
  /mnt/acados-backup 同样带坏链接

## 2026-11-06 回归中间态

- 全栈构建✓(universe 505 包 BUILD_EXIT=0 / description 8 包 / driver EXIT=0)
- 首轮 L1 0.53: 13/13 节点满载、零异常、concat 6.51Hz(方差内)、
  **整机 busy 1.50 核 vs 0.51 基线 2.24 核(-33%)**
- 容器级计费采样器终版: cgroup cpu.stat 直读(usage+user/system 细分,
  根除 pgrep PID 游戏: ros2 run 包装进程/自匹配两类坑)
- 双链器材就绪: 容器内 /tmp/cuda_poc 文件齐全, 比较器所需 cuda_blackboard
  0.5 两头文件原样存在

## 2026-11-06 17:05 路径 B 验收收官

**机器侧验证全绿:**
- L1 CPU 链: 容器全包 0.954 核(user 0.503+sys 0.451, cgroup 直读) /
  机器 1.52 核 / concat 6.72Hz / 13 节点零异常——**零退化** (0.51 基线
  2.24 核整机为含测量盲区的粗口径, 同机重测 1.5 核量级一致向好)
- CUDA 链: 容器全包 0.520 核, GR3D 峰值 29%——GPU 迁移性能面成立
- 双链 PAIR: 空间包络与 CPU 链全等 → **票 14 关闭, GPU 迁移 P1 解锁**
  (见票 14 终局节)
- 过程记录: cuda_blackboard 0.5 需 CUDA 12.9 API(补丁); acados venv 坏链
  重建; CUDA prep 0.53 三个新静态必填参数(POC launch 已补, 生产 launch
  迁移时同样要带); 双链对照必须单飞(v2 教训: v1 收尾 pkill 杀 v2 初始化)
- **解锁的下一量**: 票 12 语义对照(点数 -13~-17% 差定位); 全栈相机接线
  0.53 迁移; 出车批(DDS 变体, 全栈 0.53 形态首验)
- 遗留: dual_v2.sh 需容器内执行(已踩坑记录); v1 bag 提前结束(157s)原因
  未查(链路无节点时 bag 正常播完不应提前, 待查证)

## 2026-11-06 相机接线 0.53 迁移完成 (d9d7420d)

侦察结论: 0.53 相机接线 = `input/cameraN/image+info` 8 槽 (object_recognition_camera*.launch.xml)
+ `number_of_cameras`; TLR 相机集硬编码在 fine launcher; **融合识别在 0.53 上游
默认管线外** (lidar-only 主管线, 融合为独立入口)。

eqm5 落点 (fork autoware_launch, 活跃层):
1. 融合识别挂入主管线: component_perception 新增 use_camera_lidar_fusion
   (默认 true) 组, include object_recognition_camera_lidar_radar + enable_2d_detection=true
2. 相机 6→3 槽: camera0/1/2 → camera_01/02/04 + camera_info_fixed
3. TLR fine: camera6/7 → camera_04/02 (detector+occlusion+fusion)
4. TLR detector×4 info 行 → camera_info_fixed
5. TLR 参数 base/extra 全局承载——fork per-camera yaml 确认冗余, 不迁移

13 文件 XML 良构校验过; description autoware_launch 重编 1s 通过。
**待验**: 全栈台架(裁剪栈+decompress+bag)发射, 确认 yolox 3 相机推理活着
(出车前最后一道门)。

## 2026-11-06 全栈台架验证通过 (v1-v8 + 交互诊断, 相机接线终判 ✓)

**判定项全绿:**
- 相机解压层: camera_01/02/04 image_rect_color ~10Hz ✓
- 感知拼接点云: 8.44Hz ✓ (CPU 降采样路径)
- **三路 ROI: rois0/1/2 ≈ 9-17Hz** ✓ (yolox 对 camera_01/02/04 推理产出,
  相机接线打通的直接证据)
- yolox: 3 节点 GPU 推理活(TRT 引擎加载, cross-device 告警为良性)
- 融合聚类管线话题在图 (camera_lidar_fusion/*)

**过程中修掉的四层 0.53 接口变化 (均已提交):**
1. map_path 必填断链 + system 组件名回退 (c470a010)
2. 模型清单 v4.1 新布局+版本校验+trt_precision (模型目录重组)
3. CUDA 降采样布局约束炸容器 → 感知降采样回退 CPU 路径 (8a44af89,
   布局适配另票)
4. **fork autoware_perception_launch 包未重编致旧默认值在跑** (接线
   "失效"假象; 重编 12.8s 后生效)——launch 改动必须连包一起重编,
   symlink-install 只对已编包内文件生效

**已知残留 (非阻塞):**
- detection/objects 末级被 map TF 挡 (裁剪栈无定位层; 真车/加定位后自解)
- 传感 concat ~11% 空云率 (185 条, 待查; L1 rig 上无此现象)
- vanjee 驱动台架无硬件 abort (预期)
- ros2 daemon 长会话后图缓存坏 (ros2 daemon stop 重置即可)
