# 08: 零拷贝落地路径——微基准已量化 DDS 税 33%/核，intra 优先、agnocast 对齐版本

**Status:** ready-for-agent（**2026-11-08 更新**：车端 autoware.universe 已升 0.53、agnocast 全量到位——"升新版 autoware 完整支持"路径解除；相机侧发布适配已备：`eqm5_camera` DDS/agnocast 双路径（EQM5_AGNOCAST 门控 + ENABLE_AGNOCAST 运行选择），触点隔离于 src/eqm5_camera/src/agnocast_transport.hpp，车测卡见 src/eqm5_camera/docs/容器化与agnocast车测指南.md，架构决策见 docs/adr/0002）

## 微基准结果（2026-11-05 实测，容器内，工具 /tmp/zc_bench 不入仓）

| 场景 | CPU 占用 | 说明 |
|---|---|---|
| inter：双进程 DDS 全序列化 | **34.2%/核**（pub 15.7 + sub 18.5） | 发布+订阅两端都交税 |
| intra：单进程 use_intra_process_comms | **1.1%/核** | unique_ptr 直传，零序列化零拷贝 |

负载与实车等价：PointCloud2 64600 点×32B=2.07MB @40Hz ≈ **83MB/s**（4 路雷达
聚合）。回调含等量数据访问（非空转）。**DDS 税 ≈ 33%/核，零拷贝 31 倍差**。

实车放大：`raw_ex → crop_box×2 → ring_outlier → concat` 四跳全在
`use_intra_process=false` 下走 DDS 回环，粗算仅传感链内部搬运就吃 **~1 个
完整核**——与感知链饥饿（CUDA 票据未消费/掉率）定量吻合。

## 第一步（优先）：intra 车上复测

overlay 注释记录的 2026-10-22 bug：开启后 concat 5.7MB 大消息对
cuda_blackboard 的 compatible 订阅"回调仅一次后不再进入"，检测链全断——
这是**功能性阻塞**，不是性能问题，必须先复现/排除：

- [ ] 上车（或台架带雷达）把 overlay `pointcloud_preprocessor.launch.py`
      `use_intra_process` 置 true，跑 30 分钟看 concat→perception 链
      是否复现断流；不复现则直接保留开启，白赚 ~1 核
- [ ] 若复现：定位 rclcpp intra 大消息 bug（Humble 已有多个 intraprocess
      修复，查是否升级 rclcpp 可解），按上游 ticket 推进
- [ ] 收益确认：tegrastats 对照（票 01 数据）

## 第二步：agnocast（跨容器零拷贝，concat→perception 一跳）

**现状盘点（2026-11-05）：**
- 内核模块：✅ 已 DKMS 编译安装（宿主机 `agnocast-kmod-v2.3.3`，
  `/lib/modules/.../updates/dkms/agnocast.ko`），未加载
- 用户态：✅ **已对齐 2.3.3**（本轮完成）——`/home/autoware/src/middleware/
  external/agnocast` checkout `2.3.3` tag，8 包重编（agnocast/agnocastlib/
  agnocast_ioctl_wrapper/agnocast_components/cie×2/ros2agnocast/e2e）+
  autoware_agnocast_wrapper 重编，全绿；链接面扫描证实整个 Autoware 安装树
  只有 agnocast 自带样例链接 libagnocast，升级零爆炸半径
- agnocastd：**2.3.x 已移除**（无需守护进程，改用 agnocast_component_container_mt
  专用容器）——部署链比预期少一环

- [x] 版本对齐：容器内重编 agnocastlib 2.3.3 与内核模块同版（本轮完成）
- [ ] **宿主机（sudo，用户操作）**：`sudo modprobe agnocast`——**2026-11-05
      实测失败：ENOEXEC，dmesg 定案 "disagrees about version of symbol
      module_layout"。CRC 指纹闭环**：agnocast.ko 期望 0x25f8bfc1（NVIDIA
      官方 36.4.7 symvers）而运行内核真实值 0x847aed5a（已加载的 TZTEK 重编
      bridge.ko 与 TZTEK symvers 一致）——**本机运行的是 TZTEK 定制内核**
      （/proc/version: root@tztek-Precision-Tower-5810, tztek_version
      jp6.2_GA v6.2.1, 2025-11-24 编译；8月26 apt 升级装的 NVIDIA 官方内核
      与头文件版本字符串相同但 CRC 不同，掩盖性极强）。
- [x] **修复全链完成（2026-11-05）**：v2 脚本（config 对齐 + syncconfig +
      DKMS 重编）执行成功——模块加载、`/dev/agnocast`（major 451）出现。
      v1 的"init=live 但设备静默消失"之谜同时告破：LOCKDEP 偏移错误使
      device_create 内部损坏，config 对齐后 device_create 立即正常（反证
      根因分析正确）
- [x] **内核 ABI 实证**：容器内直调 wrapper 的
      `get_agnocast_topics`（open→ioctl GET_TOPIC_LIST）成功，内核返回
      话题数 0（无节点发布，正确）。容器侧 `/dev/agnocast` 为手动 mknod
      （c 451,0）——**容器重启后节点消失，需重建容器加 `--device
      /dev/agnocast` 或启动时补 mknod**
- [x] 宿主机开机自动加载：`/etc/modules-load.d/agnocast.conf` 已落
      （2026-11-05，重启后 systemd 自动 modprobe）
- [x] **Rust heaphook 编译 + e2e 闭环（2026-11-05 完成）**：容器装 cargo
      1.75（apt），heaphook（Cargo 项目，依赖 libc+rlsf）编译成功——注意其
      `.cargo/config.toml` 指向不存在的 vendor/ 目录，临时移开走 crates.io
      后恢复。产品部署路径
      `install/agnocastlib/lib/libagnocast_heaphook.so`。**e2e 全绿**：官方
      `launch_test test_1to1.py`（节点必须跑在 agnocast_component_container
      里，LD_LIBRARY_PATH 需含 agnocastlib/lib 供裸名 heaphook 解析）——
      test_pub/test_sub/test_ros2_sub 三项 OK，零拷贝收发断言通过。
      **裸跑两个进程会 0 收发（缺容器执行环境），勿再踩**
- [x] **业务集成尝试与回滚（2026-11-05，最终状态）**：尝试 `ENABLE_AGNOCAST=1`
      重编 4 包（cuda_pointcloud_preprocessor/shape_estimation/detected_
      object_feature_remover/raindrop_cluster_filter）→ **发现架构性死锁
      并完成回滚**：
      - 门控是编译期宏 `USE_AGNOCAST_ENABLED` 二选一：重编后的节点输入
        订阅变为 agnocast-only，而上游供给方（sensing concatenate_data）
        无 agnocast 发布能力 → 感知点云链静默断粮（比 10-22 部分断流更彻底）
      - 本 checkout（JP6/0.51 代）agnocast 支持**只有半套**：感知侧订阅
        wrapper 齐全（运行时 env 切换），传感侧发布方完全缺失；
        obstacle_segmentation 等下游也是普通 DDS
      - ~~agnocast bridge 组件在 2.3.3 不存在~~ **修正（2026-11-05 调研）**：
        bridge 自 agnocast 2.2.0 内置于 agnocastlib（standard/performance 两套
        manager，AGNOCAST_BRIDGE_MODE 默认开、随进程自启、按需懒建 per-topic
        桥）——本票 e2e test_ros2_sub 通过本身就是 A2R 桥工作的证据。
        当时断链**不应归因于无 bridge**，真因待受控复测定位（见下方调研节）
      - 回滚细节（wrapper 构建规则坑）：wrapper 头文件无条件包含
        agnocast.hpp，但其 agnocastlib 导出依赖由 wrapper **构建时** env
        门控——wrapper 无 env 重编会让下游缺头文件路径编译失败；下游重编
        还需清 cmake 缓存（导出变化不触发下游重新 configure）。最终
        wrapper 带 env=1、4 包无 env 重编，链接验证 4 包 0 agnocast 符号、
        DDS 订阅符号在 ✓
- [ ] **零拷贝真正兑现需要上游级工作（非配置可达）**：① sensing 链
      concatenate_data 等补 agnocast 发布（或升新版 autoware 的完整
      agnocast 支持/bridge）；② 相机侧 ros2_demo 的 agnocast 适配；
      ③ 届时感知/传感包统一 ENABLE_AGNOCAST=1 重编。基础设施（模块/
      设备/用户态/heaphook/e2e）已全部就绪，上游工作完成后即可启用。
      **自研 patch 路线评估（2026-11-05）**：只 patch concatenate_data
      加 agnocast 发布不够——下游 obstacle_segmentation/occupancy_grid_
      map 均为普通 DDS 订阅，agnocast 话题对它们不可见，链式 patch 会
      蔓延至整条感知链（concatenate_data + ground_segmentation +
      euclidean_cluster + occupancy_grid_map + …）且永为 upstream 分叉
（每次 pull 重放）——维护成本不划算，**除非上游社区接受该功能的
PR**。近期相机链 CPU 减负走票 09 第一步 TL 去重（票 09 硬件解码
路线 2026-11-05 已定案关闭：全路线 CPU 负收益）

## 2026-11-05 调研修正：上游方案研究完成（upstream-agnocast-solution-research.md）

后台调研报告落盘（同目录，全结论带仓库/PR 级来源）。对本票的增量：

1. **bridge 修正**（已并入上方回滚节）：撤销"无 bridge"归因，断链真因
   待查——最可能是 2.3.3 时代 R2A 桥未触发/未健壮（2.3.x 是 bridge
   打磨期），也可能 QoS 组合陷阱
2. **[ ] 受控复测（台架可做）**：单点重编 cuda_pointcloud_preprocessor
   （ENABLE_AGNOCAST=1），运行时 `ps` 找 bridge 进程 +
   `ros2 topic list_agnocast` 看 `(…bridged)` 标记，验证 R2A 桥能否把
   concat 的 DDS 点云喂进 agnocast 订阅。桥通则"半套"可安全半启用
   （桥有序列化、无零拷贝收益，但为 0.53 升级铺路）
3. **安全红旗：agnocast#947（open）**——与本车**同内核 5.15.148-tegra**
   （AGX Orin JP R36.4.4）的内核 panic 报告，最后更新 2026-03 无结论；
   上车启用前必须持续跟踪该票
4. **升级路径量化**：0.51.0（实为 2026-05-01 发布）→ universe 0.53.2 +
   core 1.10.0 + launch 0.53.0 + agnocast 2.4.1（autoware.repos 钉版）。
   传感链发布侧 crop_box/voxel_grid/random_downsample/polar_voxel_outlier
   **0.53.0 起支持 agnocast**（4 PR 已合），但 **concatenate_data 至今
   （main 0.53.2）仍 0 处 agnocast**——仅两项前置重构已合（#12873/#13113），
   wrapper 化 PR 未开。升级后：中段三跳零拷贝，concat 两端仍走桥；
   代价：kmod 2.4 重走 TZTEK 双对齐 DKMS（复用 ~/fix_agnocast_v2.sh 流程）+
   universe/core/launch 全量重编 + 相机 ros2_demo 重编
5. 自研 patch 结论维持不做（上游 concat wrapper 化 PR 大概率数周~数月内
   出现，届时 cherry-pick 单 PR 优于自维护）
- [x] **深层问题定位（2026-11-05）**：模块 init=live 却无任何设备注册痕迹
      （/proc/devices、/sys/class 均无）。config 对比（/proc/config.gz vs
      NVIDIA 头文件 .config）发现 **264 项差异**，致命项：运行内核
      **CONFIG_LOCKDEP=y**（改变 spinlock/mutex 等结构体布局）而头文件
      config 无；运行内核 **CONFIG_KPROBES=y**（agnocast exit hook 用
      tracepoint）头文件 config 无。symvers 换血只对齐符号 CRC，头文件
      内联的结构体偏移全错 = 内存破坏级（device_create 静默失败即是症状）。
      **symvers 换血方案判定不安全，已弃用**
- [x] v2 修复脚本已备：`~/fix_agnocast_v2.sh`（卸载旧模块 → 构建树 .config
      替换为 TZTEK 运行内核 config（备份 ~/tztek_kernel.config）→
      `make modules_prepare` → DKMS 重编（TZTEK symvers 复检换入）→ 加载
      验证）。**待用户 sudo bash ~/fix_agnocast_v2.sh 执行**
- [ ] **上车（sudo，用户操作）**：`sudo modprobe agnocast`，确认
      `lsmod | grep agnocast` 与 `/dev/agnocast` 出现。**容器无需任何操作**：
      `autoware-eqm5` 是 `Privileged: true` 特权容器，/dev 与宿主机共享
      （实测 nvhost/nvmap 全可见），模块加载后设备节点自动进容器
- [ ] 加载成功后：**容器内**验证 `ls /dev/agnocast`（Privileged 特权容器
      /dev 与宿主机共享，无需重建容器）+ `agnocast_e2e_test`（已重编为
      2.3.3）跑通内核态链路
- [ ] **容器内**：`ls /dev/agnocast` 确认可见，跑 `agnocast_e2e_test`
      （已是 2.3.3）验证内核态链路通
- [ ] 传感链切换 `agnocast_component_container_mt` + `ENABLE_AGNOCAST=1`，
      验证 concat→perception 跳零拷贝生效
- [ ] tegrastats 对照量化

## Blocked by: 上车/台架（第一步）；sudo（第二步模块加载）

## Comments

**2026-11-05 创建：** 微基准与现状盘点来自用户"零拷贝测试能不能先做"的
追问。结论：测试已做（上表），intra 是低垂果实（无新基础设施，风险=复现
10-22 的功能性 bug），agnocast 是完整方案（多一步版本对齐 + 模块加载）。
