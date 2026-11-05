# 调研：Autoware 上游 agnocast 零拷贝完整解决方案（2026-11-05）

**Status:** ready-for-human（引用调研，供票 08 / 09 决策参考）
**调研方式：** 直接抓取 GitHub 仓库源码/CHANGELOG/API（autowarefoundation/agnocast、
autowarefoundation/autoware、autowarefoundation/autoware_universe、
autowarefoundation/autoware_core、autowarefoundation/autoware_launch、
autowarefoundation/agnocast_doc），并与车机本地 checkout
（`/home/nvidia/autoware/src/`，universe 0.51.0 + agnocast 2.3.3 + autoware_core 1.8.0）
交叉验证。WebSearch 配额耗尽期间，全部结论以仓库原文为据。

**版本事实基线（重要修正）**：车机的"0.51 代"checkout 实际发布日期为
**0.51.0 = 2026-05-01**（非 2025 年中），对应 agnocast 2.3.3（2026-04-02）、
autoware_core 1.8.0。来源：universe `sensing/autoware_pointcloud_preprocessor/CHANGELOG.rst`
（0.51.0 (2026-05-01)）；车机本地 `src/universe/autoware_universe/.../package.xml` `<version>0.51.0</version>`。

---

## 一、autoware 当前 agnocast 集成完整状态

**结论先行：** 截至 2026-11-04 的 universe main（0.53.2），agnocast 迁移是一场
**全栈大规模工程**（62 个 universe 包依赖 wrapper，182 个标题含 agnocast 的 PR），
由总跟踪票 **[autowarefoundation/autoware#7007（open）"Apply
`autoware::agnocast_wrapper::Node` across Autoware"](https://github.com/autowarefoundation/autoware/issues/7007)**
统一推进。**传感链发布侧（crop_box/downsample/polar_voxel_outlier）已支持
agnocast，从 0.53.0（2026-09-29）开始；但 concatenate_data 与
pointcloud_accumulator 至今（main）仍无 agnocast 代码** —— 票 08 观察到的
"半套支持"在最新上游仍未补全，只是缺口从整条传感链缩小到"汇聚节点"一个点。

### 1.1 集成架构（wrapper 双方法，Method 2 为主路径）

- wrapper 包已不在 universe，位于 **autoware_core 仓库
  `common/autoware_agnocast_wrapper`**（autoware.repos 钉 autoware_core 1.10.0）。
  车机 checkout 里同一位置已存在（`src/core/autoware_core/common/autoware_agnocast_wrapper`，v1.8.0）。
  来源：<https://github.com/autowarefoundation/autoware_core/tree/main/common/autoware_agnocast_wrapper>
- **Method 1（宏 + 自由函数）**：单话题级，`AUTOWARE_CREATE_PUBLISHER3` /
  `ALLOCATE_OUTPUT_MESSAGE_UNIQUE` 可在普通 `rclcpp::Node` 上做 agnocast 发布
  —— 这正是传感链发布侧应采用的形态。来源：wrapper README
  "Macro + Free Function API" 节（<https://github.com/autowarefoundation/autoware_core/blob/main/common/autoware_agnocast_wrapper/README.md>）
- **Method 2（`agnocast_wrapper::Node`，默认）**：整节点切换，agnocast 后端下
  **不创建 rcl_node_t / DDS participant**，退出 discovery、消除 RMW 线程。
  来源：issue #7007 正文；wrapper README "Two Integration Approaches"。
- 构建期/运行期双轴开关：编译期宏 `USE_AGNOCAST_ENABLED`（由
  `autoware_agnocast_wrapper_setup()` 定义）+ 运行期环境变量 `ENABLE_AGNOCAST`
  （逐节点在构造时读定、终身不变）。来源：wrapper README "Build modes" 表。
- 2026-10 的迁移浪潮集中在 planning/system（mrm_*、trajectory_gate、
  driving_mode_manager、redundancy_* 等，PR #13477–#13491、#13456、#13487 等，
  均已合并）；感知侧 19 个包已引用 agnocast（本地 sparse-checkout grep 实测，
  含 euclidean_cluster、shape_estimation、raindrop_cluster_filter、
  detected_object_feature_remover、image_projection_based_fusion、
  multi_object_tracker、map_based_prediction、probabilistic_occupancy_grid_map 等）。
- CI 侧：PR **[#13360（open）](https://github.com/autowarefoundation/autoware_universe/pull/13360)**
  正文明确 "**62 Universe packages depend on autoware_agnocast_wrapper**"，正在加
  `ENABLE_AGNOCAST=1` 差分构建 job。

### 1.2 传感链（sensing）逐节点状态（universe main，2026-11-04）

| 节点 | agnocast 发布侧 | 开始版本/PR | 来源 |
|---|---|---|---|
| crop_box_filter | ✅（Method 2） | 0.53.0 / PR [#13384](https://github.com/autowarefoundation/autoware_universe/pull/13384)（合并 2026-09-29） | 本地 sparse clone `sensing/autoware_pointcloud_preprocessor` CHANGELOG.rst 0.53.0 节 |
| voxel_grid_downsample_filter | ✅ | 0.53.0 / PR [#13072](https://github.com/autowarefoundation/autoware_universe/pull/13072) | 同上 |
| random_downsample_filter | ✅ | 0.53.0 / PR [#13386](https://github.com/autowarefoundation/autoware_universe/pull/13386) | 同上 |
| polar_voxel_outlier_filter（ring_outlier 的后继） | ✅ | 0.53.0 / PR [#13383](https://github.com/autowarefoundation/autoware_universe/pull/13383)（订阅侧 agnocast 更早，0.47 时代 #12393/#12484） | 同上 |
| blockage_diag | ✅ | 0.53.0 之后（main，#13074，2026-10-01 合并） | CHANGELOG + PR 搜索 |
| **concatenate_data / concatenate_and_time_sync_node** | ❌ **仍无（0 处 agnocast 引用，main 实测 grep）** | 无 | 本地 clone `src/concatenate_data/`+`include/.../concatenate_data/` grep = 0 |
| pointcloud_accumulator | ❌ | 无 | 同上 grep = 0 |
| Filter 基类基础设施 | ✅ `FilterBase<NodeT>` 模板化 + `AgnocastFilter = FilterBase<agnocast_wrapper::Node>`，输出经 `NodeT->create_publisher()` 在 agnocast 构建下即 agnocast 发布 | PR [#13331](https://github.com/autowarefoundation/autoware_universe/pull/13331) | `filter.hpp` L134-141、`filter.cpp` L510 |
| cuda_pointcloud_preprocessor | 订阅侧 ✅（agnocast 收 PointCloud2）；**输出走 cuda_blackboard GPU 零拷贝（`CudaBlackboardPublisher<CudaPointCloud2>`），不经 agnocast** | 0.47 前 #10812、`ENABLE_AGNOCAST` 构建门控 #11255（0.49.0） | 本地 clone `cuda_pointcloud_preprocessor_node.hpp` L154、`cuda_pointcloud_preprocessor_node.cpp` L215 |

### 1.3 concatenate_data 的在途铺垫（注意：还不是 agnocast 化）

- **PR [#12873](https://github.com/autowarefoundation/autoware_universe/pull/12873)
  "make the concatenation core ROS-runtime-free"（已合并 2026-10-15）**：
  `CombineCloudHandler`/诊断等核心与 rclcpp 解耦，节点话题/参数/输出不变。
  这是 wrapper::Node 化的必要前置。
- **PR [#13113](https://github.com/autowarefoundation/autoware_universe/pull/13113)
  "add a ROS-runtime-free concatenator that owns the whole collector lifecycle"
  （已合并 2026-11-04，一天前）**：拼接核心完全脱离节点生命周期。
  两 PR 均为离线流水线（#12874 Python bindings）服务，正文未提 agnocast；
  但把核心做成"可由非节点上下文驱动"后，Method 2 迁移只剩壳层工作。

**对照 0.51（车机）**：本地 checkout 实测 —— 0.51 的
`pointcloud_preprocessor/CMakeLists.txt` 仅 register 了 polar_voxel_outlier_filter
与 blockage_diag 两个节点（`AGNOCAST_EXECUTOR CallbackIsolatedAgnocastExecutor`），
`filter.hpp` 0 处 agnocast、concatenate_data 0 处。即 0.51 的传感链只有
"两个边缘节点的订阅侧 agnocast"，无任何发布侧能力 —— 与票 08 的"半套"结论一致。

---

## 二、agnocast 2.3.x 之后 bridge / DDS 兼容方案的演进

**结论先行：** v2 架构确实移除了 v1 的独立 agnocastd，但 **Agnocast-ROS 2 Bridge
自 2.2.0（2026-02-19）起就内置在 agnocastlib 里**（非独立组件），按 IPC 命名空间
单进程 bridge manager 惰性创建 per-topic 桥，**当前默认开启**。
**票 08 中"agnocast 2.3.3 无 bridge 组件"的判断需要修正** —— 2.3.3 源码里有
完整的 bridge（standard/performance 两模式），且票 08 自己的 e2e
`test_ros2_sub` 通过恰恰说明 A2R 桥在当时已工作。

### 2.1 bridge 演进时间线（来源：`src/agnocastlib/CHANGELOG.rst`，本地 clone）

- **2.2.0（2026-02-19）**：bridge 落地。`add bridge mode (#741)`、
  `RosToAgnocastBridge (#787)`、`bridge_manager (#790)`、`AgnocastToRosBridge (#794)`、
  r2a/a2r 插件合一（#1064）。CHANGELOG 行号 395-431（2.2.0 节内）。
- **2.3.x（2026-03~04）**：bridge 打磨（shutdown contention、CIE 调度、
  `create bridge with checking ros2 pub/sub #1164` 等）。
  **2.3.3 tag 实测**：<https://github.com/autowarefoundation/agnocast/tree/2.3.3/src/agnocastlib/src/bridge>
  下有 `standard/`、`performance/` 两套 manager/loader/event_loop；
  `agnocast_bridge_utils.cpp` 读 `AGNOCAST_BRIDGE_MODE`（未知值回退 STANDARD）；
  `agnocast_utils.cpp` 注释明言 "The bridge process is spawned ..."（随 agnocast 进程拉起）。
- **2.4.0（2026-09-01）**：performance bridge manager 更名为统一 bridge manager
  （#1513）；`AGNOCAST_BRIDGE_MODE=1/standard、2/performance` 成为向后兼容别名。
- **2.4.1（2026-09-25，当前 stable，autoware.repos 钉此版）**：bridge 服务桥修复等。
  来源：autoware meta PR [#7327](https://github.com/autowarefoundation/autoware/pull/7327)。

### 2.2 官方 bridge 语义（agnocast_doc，成文于 2.4 时代）

文档：<https://autowarefoundation.github.io/agnocast_doc/main/migration-guide/bridge/>
（源文件 `autowarefoundation/agnocast_doc` 仓库 `docs/migration-guide/bridge.md`）

- **agnocast 话题对普通 DDS 订阅者天然不可见**，必须经 bridge 转发（A2R 方向）；
  反向同理（R2A）。回环消息由 bridge 内部逻辑自动抑制。
- bridge 默认开启（`AGNOCAST_BRIDGE_MODE=on` 为默认；`off` 仅当全系统 agnocast 化后）；
  每个命名空间一个 bridge manager 进程，**按需懒建**：同一话题同时存在 agnocast
  端点与 ROS 2 端点时才建桥，端点消失即拆。
- 验证手段：`ros2 topic list_agnocast` 输出 `(Agnocast enabled)` /
  `(Agnocast enabled, bridged)` / `WARN: one or more necessary bridges are not running`
  三态（`docs/ros2-cli/index.md` Table 1 全组合枚举）；`ros2 agnocast bridge-daemon-status`、
  `ros2 agnocast -v`（kmod/heaphook/agnocastlib 版本一致性检查）。
- 高吞吐可选预编译 bridge 插件：`ros2 agnocast generate-bridge-plugins --all`。
- QoS：A2R 内部 ROS 2 发布固定 Depth 10 / Reliable / TransientLocal；R2A 内部
  agnocast 发布固定 Depth 10 / TransientLocal；R2A 的 DDS 订阅继承外部 agnocast
  订阅者 QoS（注意 Volatile pub + TransientLocal sub 组合会连不上）。

### 2.3 混合部署官方推荐

- **逐节点迁移、bridge 兜边界**是官方路线：issue #7007 原文
  "The Agnocast ROS 2 Bridge forwards messages between Agnocast and `rclcpp::Node`
  peers, so there is no need to stay on `rclcpp::Node` and each node can be
  migrated independently."
- **单机约束**：agnocast 原生零拷贝仅限同 ECU + 同 IPC namespace；跨容器必须
  `--ipc=host`（或共享 IPC namespace）+ `--device /dev/agnocast`；不同 IPC
  namespace 的容器会经 bridge 走 DDS（有序列化，零拷贝失效）。
  来源：agnocast_doc `docs/tips/containers.md`、`docs/index.md` Limitations。
- **跨 ECU**：bridge **不会**自动跨 ECU 建桥（各端只见本地端点）；
  自动远端发现+按需建桥在官方 roadmap（agnocast_doc index.md Limitations 节）。
- ABI 约束：pub/sub 内存布局必须逐字节一致，跨容器构建时
  `_GLIBCXX_USE_CXX11_ABI` 不匹配会**静默读脏数据**（非显式报错）。
- 同一话题名只能一种消息类型（agnocast 域内）。

---

## 三、官方启用的完整操作步骤

**结论先行：** 与票 08 已走通的路径本质一致（PPA 版本钉死的 kmod+heaphook、
源码编 ROS 包、`modprobe`、`ENABLE_AGNOCAST=1`+LD_PRELOAD heaphook+agnocast
容器），官方文档多出的关键项是：**版本三方一致性强制校验**（kmod minor 与
agnocastlib 必须同 minor，heaphook 必须完全同版，不符则进程启动即退出）、
**AGNOCAST_BRIDGE_MODE 默认开启**、**发现代理由 agnocast 自启**。

官方步骤（agnocast_doc `docs/environment-setup/index.md`，本地已抓全文）：

1. **PPA + 安装**（宿主机）：
   - GPG `CFDB1950382092423DF37D3E075CD8B5C91E5ACA`，
     `http://ppa.launchpad.net/t4-system-software/agnocast/ubuntu`
   - `sudo apt install agnocast-kmod-v2.4.0 agnocast-heaphook-v2.4.0`（版本钉死命名）
   - **容器内跳过 kmod**（"The kernel module must be installed on the host system"）；
     DKMS 需要与运行内核匹配的 headers，**自编译内核需手动备好 headers**
     （agnocast-kmod Makefile 兼容注释覆盖 5.15：v5.17 以前 `-std=gnu89`、
     v6.4 以前 Makefile include 差异均有适配）。
2. **ROS 包源码编**（rosdistro 尚未发布，见 issue
   [#5968](https://github.com/autowarefoundation/autoware/issues/5968)）：
   `git clone --branch 2.4.0 …/agnocast && colcon build`。
3. **加载**：`sudo modprobe agnocast`（mempool 参数 `mempool_num` 默认 4096、
   `mempool_size_gb` 默认 16GB —— **虚拟地址空间，按需分页**；池耗尽 = malloc
   返回 NULL 直接崩，需预估调大）。开机自载：`/etc/modules-load.d/agnocast.conf`。
4. **运行时**：`ENABLE_AGNOCAST=1` + `LD_PRELOAD=libagnocast_heaphook.so` +
   容器用 `agnocast_components` 的 `agnocast_component_container[_cie|_mt]`。
   官方封装在 wrapper 的 `launch/agnocast_env.launch.xml`（车机本地已有）：
   `use_agnocast` arg 默认取 `ENABLE_AGNOCAST` env；heaphook 路径默认
   `/opt/ros/$ROS_DISTRO/lib/libagnocast_heaphook.so`；自动切换 container 包/可执行名。
   注意 heaphook **不能与其他 hook 同类分配函数的库叠加**（agnocast_doc stage1.md 警告）。
5. **Autoware 侧一键安装**：meta 仓库 ansible 角色 `ansible/roles/agnocast`
   （README + tasks/main.yaml 本地已抓）：处理 PPA/IPv6 兼容/headers 检测/容器检测，
   `ansible-playbook autoware.dev_env.install_dev_env --tags agnocast -e agnocast_version=<v>`；
   官方安装文档将 agnocast 并入 `--tags core`
   （autoware-documentation `docs/installation/autoware/core-source-installation.md`）。
6. **校验**：sample application 收发、`ros2 agnocast -v`（三方版本一致性）、
   `ros2 topic list_agnocast`、e2e（`scripts/test/e2e_test_1to1.bash` 等）。
7. **升级**（`docs/environment-setup/upgrading.md`）：三方**同版**升级；
   **minor 升级（如 2.3.x→2.4.x）kmod 与 agnocastlib 必须一起升**（syscall API 变化）；
   patch 升级安全；`scripts/switch_kmod.bash <ver>` 支持宿主机独立换 kmod
   （换前必须停所有 agnocast 进程）。
8. **系统配置**：CIE 实时调度需调 RT throttling
   （`kernel.sched_rt_runtime_us=980000`，`docs/environment-setup/configuration.md`）。

**与车机实测步骤的差异**：票 08 已完成 DKMS（TZTEK symvers+config 双对齐 v2 脚本）、
heaphook 编译、e2e 闭环 —— 基础设施与官方要求一致。差异点：① 车机 agnocast 2.3.3
是 minor 分支旧版，上游已到 2.4.1，若升级需 kmod+lib 同步重编（kmod 又要过一次
TZTEK 双对齐流程）；② 官方现在预期 bridge 默认开（2.3.3 时代为 standard 模式，也默认）；
③ 官方 ros2agnocast CLI 已有 `-v` 版本一致性/`bridge-daemon-status` 等 2.4 工具。

---

## 四、版本升级路径（0.51 → agnocast 完整支持）

**结论先行：** agnocast 已进入 autoware 主 manifest（"autoware.main"），是
**一等公民但处于过渡期源码编译状态**。从 0.51 到"传感链发布侧完整"的最短路径是
**universe ≥ 0.53.0 + autoware_core ≥ 1.10 + agnocast 2.4.x**，属**中版本跳跃**
（0.51.0→0.53.2，半年），无专门迁移文档，按官方 vcs2l manifest 重 checkout+全量重编；
**concatenate_data 仍未 agnocast 化，升到 0.53.x 后传感链汇聚点依旧走 DDS/bridge**。

- **agnocast 进入 autoware.main 的凭证**：meta 仓库 `repositories/autoware.repos`
  钉 `core/agnocast: autowarefoundation/agnocast @ 2.4.1`，注释明言过渡期源码编、
  rosdistro 化后转 apt（跟踪 issue
  [#5968](https://github.com/autowarefoundation/autoware/issues/5968)，2025-04 建）。
  同时钉 `universe/autoware_universe @ 0.53.2`、`launcher/autoware_launch @ 0.53.0`、
  `core/autoware_core @ 1.10.0`。
- **agnocast 版本节奏**（agnocastlib CHANGELOG）：2.3.3（2026-04-02）→ 2.3.4
  （05-21）→ 2.3.5（06-09）→ **2.4.0（09-01，kmod syscall API 变化，minor 档）**
  → 2.4.1（09-25）。meta 仓库逐版 bump PR：#6976/#7122/#7150/#7292/#7327。
- **universe 节奏**（CHANGELOG.rst）：0.51.0（2026-05-01）→ 0.52.0（06-30）→
  0.53.0（09-29，传感链四滤波器 agnocast 化入口）→ 0.53.1/0.53.2（main）。
- **wrapper 能力差**（车机 1.8.0 → 上游 1.10.0，本地 CHANGELOG.rst 对比）：
  1.10.0 新增 `autoware_node` launch action（#1457，launch 层按 use_agnocast
  逐节点切换并保持其余节点不进 agnocast）、generic pub/sub 包装、polling All
  策略、client 响应 shared_ptr 化等；并移除了 launch 里拉起 discovery agent
  （agnocast 自启，#1451）。autoware_launch main 的传感链已开始用
  `autoware_node` action（`pointcloud_crop_boxes.launch.xml` 实测）。
- **无 0.51→0.53 专门迁移指南**（未找到；官方升级路径即重 checkout manifest +
  全量重编 + 按包跑 differential）。结构上无破坏性仓库迁移（车机已是 monorepo
  分层结构，与上游一致，升级=换版本号），主要工作量在 agnocast 2.4 kmod 的
  TZTEK 重编 + universe/core 全量重编 + 回归。
- 感知侧行为变化提示：0.53 的 polar_voxel_outlier_filter 已是
  `agnocast_wrapper::Node`（Method 2），`ENABLE_AGNOCAST=1` 时其输出即 agnocast
  发布 —— 对本车"crop_box→ring_outlier→concat"链，升级后中段可零拷贝，
  但 concat 输入端需 bridge（R2A）兜底或等 concat 迁移。

---

## 五、传感链发布侧在途 PR / issue（上游管道）

**结论先行：** **未找到**直接给 concatenate_data 加 agnocast 的 PR/issue（全量搜索，
0 条）；但有明确的前置重构链已全部合入，且官方有"全系统 agnocast 化"总票，
判断 concatenate_data 的 wrapper 化是既定路线的待办，只是尚未开 PR。

| 项 | 状态 | 链接 |
|---|---|---|
| 总跟踪票：全 Autoware 迁移到 wrapper::Node | open（2026-04-12 建，附进度图与完成定义） | <https://github.com/autowarefoundation/autoware/issues/7007> |
| 拼接核心去 ROS 化（前置 1） | ✅ 合并 2026-10-15 | [autoware_universe#12873](https://github.com/autowarefoundation/autoware_universe/pull/12873) |
| 拼接器自持生命周期（前置 2） | ✅ 合并 2026-11-04 | [autoware_universe#13113](https://github.com/autowarefoundation/autoware_universe/pull/13113) |
| 离线 Python 流水线（复用 concat core） | #12874 / #13113 关联 | PR 搜索结果 |
| `ENABLE_AGNOCAST=1` CI 差分构建 | open（2026-09-09 建） | [autoware_universe#13360](https://github.com/autowarefoundation/autoware_universe/pull/13360) |
| rosdistro 化 agnocast（终态） | open | [autoware#5968](https://github.com/autowarefoundation/autoware/issues/5968) |
| GPU IPC（CUDA device memory 零拷贝进 agnocast） | **open** #1508（2026-09-18，接替 closed 未合并 #1179 与 draft #1474） | [agnocast#1508](https://github.com/autowarefoundation/agnocast/pull/1508) |
| Jetson 内核 panic（AGX Orin，JP R36.4.4，**kernel 5.15.148-tegra，与本车同内核**） | **open**（2026-01-21 建，最后更新 2026-03-20） | [agnocast#947](https://github.com/autowarefoundation/agnocast/issues/947) |
| heaphook 在 glibc<2.35（DRIVE OS 6/Ubuntu 20.04）死锁 | ✅ 已修（#1211/#1215，2026-04） | [agnocast#1211](https://github.com/autowarefoundation/agnocast/issues/1211) |

---

## 六、对本车机的建议路径（结合 TZTEK 定制内核约束）

1. **近期（票 08 第一步不变）**：intra-process 复测仍是最快兑现 ~1 核的路；
   agnocast 不动。理由：上游 concatenate_data 缺口未补，0.51 上任何
   `ENABLE_AGNOCAST=1` 重编依旧断链。
2. **票 08 结论修正一项（重要）**：**"2.3.3 无 bridge"不成立**。2.3.3 源码含
   standard/performance 两套 bridge manager（`src/agnocastlib/src/bridge/`），
   `AGNOCAST_BRIDGE_MODE` 默认 STANDARD、随进程自启；票 08 的 e2e
   `test_ros2_sub` 通过本身就是 A2R 桥工作的证据。⇒ 当时的"感知侧开 agnocast
   后点云链静默断粮"**不应归因于无 bridge**，建议在 2.3.3 基础设施仍就绪的
   现状下做一次**受控复测**：单点重编 cuda_pointcloud_preprocessor
   （`ENABLE_AGNOCAST=1`），运行时用 `ps` 找 bridge 进程 /
   `ros2 topic list_agnocast` 看 `(…bridged)` 标记（ros2agnocast 2.3.3 已有
   list_agnocast），确认 R2A 桥是否真的把 concat 的 DDS 点云喂进了 agnocast
   订阅。若桥通，"半套"状态即可安全地半启用（感知侧收 DDS→agnocast 桥），
   虽无零拷贝收益（桥有序列化），但为 0.53 升级铺验证路径。
3. **中期（若零拷贝收益被立项）**：整链对齐 0.53.x（universe 0.53.2 +
   core 1.10 + launch 0.53.0 + agnocast 2.4.1）。代价：agnocast 2.4 kmod 重走
   TZTEK symvers+config 双对齐 DKMS（复用 `~/fix_agnocast_v2.sh` 流程）+
   universe/core/launch 全量重编 + 相机 `ros2_demo` aarch64 重编。收益面：
   crop_box×2/downsample/polar_voxel_outlier 四跳中三跳 agnocast 零拷贝 +
   全感知侧订阅零拷贝；concat 输入输出仍需 bridge（DDS 序列化一跳）。
4. **风险对冲**：agnocast#947（与本车同内核 5.15.148-tegra 的 panic 报告，
   open、无结论）——上车启用前持续跟踪该票；TZTEK 内核又是二阶定制（票 08
   已证 symvers 换血不可行，必须 config 对齐重编），每次 agnocast minor 升级
   都是一次内核模块重编工程。建议把"agnocast 升级频率"纳入决策：钉 2.4.1
   并只在 minor 需求出现时再动。
5. **不值得做的**：自研 patch 补 concat 发布侧（票 08 已论证链式蔓延 + 永久
   fork）。上游 concat core 重构刚合（11-04），社区 wrapper 化 PR 大概率数周
   ~数月内出现，届时 cherry-pick 单 PR 远优于自维护。

---

## 附：本次调研直接引用的关键源（全部 2026-11-05 抓取/克隆实测）

- <https://github.com/autowarefoundation/agnocast>（main=2.4.1；本地 clone 含
  `src/agnocastlib/CHANGELOG.rst`、`src/agnocastlib/src/bridge/`、tag 2.3.3 对比）
- <https://github.com/autowarefoundation/agnocast_doc>（environment-setup、
  migration-guide/{index,stage1,stage2,bridge}.md、tips/containers.md、
  ros2-cli/index.md、index.md Limitations —— 本地全文已抓至 /tmp/agnocast_research/docs/）
- <https://github.com/autowarefoundation/autoware>（`repositories/autoware.repos`、
  issues #5968/#7007、PR #7327、ansible/roles/agnocast）
- <https://github.com/autowarefoundation/autoware_universe>（本地 sparse clone：
  sensing/autoware_pointcloud_preprocessor + autoware_cuda_pointcloud_preprocessor
  + perception 全目录 agnocast grep；PR #13072/#13331/#13360/#13383/#13384/#12873/#13113）
- <https://github.com/autowarefoundation/autoware_core>（common/autoware_agnocast_wrapper
  README/CHANGELOG/launch/agnocast_env.launch.xml；本地 clone）
- <https://github.com/autowarefoundation/autoware_launch>（autoware_universe_launch/
  autoware_sensing_launch 各 launch.xml agnocast 接线）
- <https://github.com/autowarefoundation/autoware-documentation>
  （docs/installation/autoware/core-source-installation.md agnocast 段）
- 车机本地：`/home/nvidia/autoware/src/`（universe 0.51.0 / agnocast 2.3.3 /
  core 1.8.0 / wrapper 1.8.0 实测）；同目录票
  `08-zero-copy-bringup.md`、`09-nvjpeg-gpu-decode.md`
