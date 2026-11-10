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

## 2026-11-09 判死: intra 第一步对 CUDA 生产链不适用 (实车实证, 用户质询触发)

实车真实雷达流下置 `use_intra_process:=true` (fork lidar.launch.xml 新增透传,
l1_live_ab.sh intra=on, 产物 l1_live_dds_intraon_20261109_160747):

**结果: 5 组件构造即失败**, rclcpp 抛 "intraprocess communication allowed
only with volatile durability"——CUDA 组件构造中创建的 cuda_blackboard
negotiated 话题是 transient_local, 节点级 intra 直接拒绝
(cuda_blackboard 测试 fixture 注释自证此设计约束:
"node-wide intra-process would reject negotiated's transient_local topic")。
2026-10-22 的"compatible 订阅回调仅一次"bug 与此同族, 重新定性: 不是
rclcpp 大消息 bug, 是 intra 与 cuda_blackboard 生态的设计级冲突。

**更重要的认知修正: intra 对 CUDA 链本来就没有增量**。0.53 CUDA 链
(preprocessor→concat) 组件间输入/输出已是 cuda_blackboard GPU shm 零拷贝
(CudaBlackboardPublisher/Subscriber, 源码实证)——票 08 微基准的 "~1 核
DDS 拷贝税" 是 CPU 链四跳时代的账。CUDA 生产链的跨进程拷贝只剩两处:
①驱动→crop 第一跳 (跨进程, intra 本来就救不了); ②concat→感知输出一跳
(跨容器)。两者都只有跨进程零拷贝 (agnocast 类方案) 能救。

**结论**: 票 08 第一步关闭 (不适用); 零拷贝路线收敛为"跨进程跳的 agnocast
化"——雷达驱动发布侧改造 (上游 Method 1) 与 concat→感知跳, 收益锚定为 CPU/
内存带宽而非帧率 (票 17 实车 A/B: DDS 已 10Hz 全速)。

## 2026-11-10 vanjee_points 发布侧 agnocast 改造落地（ DDS 缺省回归全绿）+ SIGBUS 遗留

**改造**（提交 1110ea6，模式 = eqm5_camera/ADR-0002 同款双路径）：
- 触点隔离 `src/nebula_vanjee/.../vanjee_agnocast_transport.hpp`：`publish_from`
  组合式接口（agnocast loaned 指针不能 release() 成 std::unique_ptr——删除器
  不同会破坏 shm 池；生命周期必须留在发布器内部）；fill 走 resize+memcpy
  （shm loaned 消息禁 move 赋值 vector 字段——会移交 CPU 堆指针）
- 双轴：编译门 `EQM5_AGNOCAST=ON`（EQM5_AGNOCAST_ENABLED + USE_AGNOCAST_ENABLED
  双宏，wrapper 头全文在 USE_AGNOCAST_ENABLED 内）+ 运行门 `ENABLE_AGNOCAST=1`
  （transport 头自管 env 判定）
- **绕开 wrapper 库 use_agnocast()**：/home/autoware install 的 wrapper 库编译
  flags 无 USE_AGNOCAST_ENABLED → 库内 use_agnocast() 恒 false，自由函数
  create_publisher 永远 DDS 回退（昨天 B 组"agnocast 9.99Hz"的 compatible
  callback 警告同根因——**昨天所谓 agnocast 实车数据实为 DDS 回退路径**，
  A/B 持平的真正解释）, 主树 wrapper 库重编（带宏）是后续要务
- switchable main：`autoware_agnopcast_wrapper_register_node` 宏生成 main
  （wrapper init + ENABLE_AGNOCAST env 运行期切 agnocast/rclcpp executor；
  编译期临时置 env 让宏接好 agnocast 侧接线）
- 车机接线三坑：①CMake 需要 source /home/autoware/install（wrapper 传递依赖）；
  ②裸名 -l 需 target_link_directories；③**agnocast 库必须显式进 NEEDED 闭包**
  （链接 agnocast target——dlopen 组件的符号经 NEEDED 闭包解析，LD_LIBRARY_PATH
  兜底无效）
- **agnocast 使能态已证**：四路在线 + /dev/agnocast fd×4 + DDS 侧
  pointcloud_raw_ex 消失（agnocast 单路径行为标志）
- **DDS 缺省回归全绿**：编译 + 26 gtest + 车机四雷达 10.003Hz（宿主机探针）

**遗留 SIGBUS**（agnocast 使能态、订阅端接入后发布端 exit -7）：
- 已排除：内核池 16GB 充足、heaphook/agnocastlib 2.4.1 版本对齐、heaphook
  已 LD_PRELOAD
- 已观察：发布端 fill（resize 触发 hooked 分配）时 SIGBUS；gdb run 单路时
  ADD_PROCESS failed: Invalid argument（kmod 进程表残留嫌疑——异常死亡进程
  未从内核表清理）；kmod reload 与 dmesg 现场**需要 sudo**（会话无免密）
- 下一步（用户在场）：sudo modprobe -r agnocast && modprobe agnocast（清内核
  态）→ 重跑 l1_live_ab.sh agnocast → 复发则 gdb attach 发布进程抓 SIGBUS
  现场；dmesg 查 bus error 内核侧日志

## 2026-11-10 续：SIGBUS 未复发（n=2）+ 全链真通数据 + 两个新发现

**机器重启（内核态全新）后**：agnocast kmod 随持久化配置自动加载；重跑
l1_live_ab.sh agnocast 两轮（60s×2）：
- **SIGBUS 零复发**（4 wrapper 存活、died=0）→ 前两轮 SIGBUS 与 kmod 会话
  内核态残留强相关（异常死亡进程未清理 + modprobe -r 因 "Module is in use"
  失败——**kmod 引用计数泄漏**实证：无任何进程持有 /dev/agnocast fd 仍
  "in use"，vma 引用未随异常死亡释放，agnocast kmod 自身缺陷）
- **全链真通数据**：concat 输出 30 万点/帧（XYZIR 16B 布局）经 DDS 可见，
  发布→订阅→拼接完整跑通；discovery agent 会把 agnocast 话题注册进 DDS
  发现（raw_ex 的 DDS 侧可见 Publisher=1/Subscription=3，数据仍走 shm）
- **concat 处理节拍异常（待查）**：processing 46.87→122.33Hz 逐轮加速
  （DDS 基线 10Hz）——agnocast 投递节拍下 concat 匹配策略（宽窗口
  0.15/0.45 回放值 + 未授时）行为失控，输出时序一致性存疑；实车授时 +
  窗口收紧 0.05/0.2（AGENTS 票 19 口径）后复测
- /var/crash 有一枚 2026-11-09 15:01 的 ros2 crash（B 组实验时段，与
  SIGBUS 关系未查）

**当前生产形态**：雷达 DDS（同二进制去 env），四雷达 front 9.98/rear
9.92Hz 宿主机探针确认。agnocast 使能路径完整保留（EQM5_AGNOCAST=ON 编译
二进制 + ENABLE_AGNOCAST=1 + heaphook PRELOAD 即切）。

**遗留清单**：①SIGBUS 偶发性（n=2 通过，机制未定位，kmod 引用泄漏 bug
上报上游候选）②concat 节拍 ③主树 wrapper 库带宏重编（use_agnocast 恒假
修正）④A2R 数据桥确认（当前 discovery 注册仅发现层）。

## 2026-11-10 续②：实车 concat 丢帧诊断与容量结论（用户观测态 5.5Hz）

**诊断数据链**：四源 UDP socket per-socket drops 定位——丢包 100% 集中雷达
socket（front 28.9万/rear 15.8万/right 1.3万/left 0，DDS 与观测流量零丢包）；
驱动 rcvbuf=1MB < 每帧包簇（~500包）突发 → 瞬态溢出。

**干预记录**（全部实测）：
| 动作 | 结果 |
|---|---|
| rcvbuf 1MB→8MB（代码默认值，保留） | 防溢出恶化 ✓，但不解决消费瓶颈 |
| renice -10 解码 | 队列清零但 concat 5.5→3Hz，**负优化已撤** |
| 绑核隔离（避收包核8） | 无效（丢包率继续爬） |
| 杀 rviz×2 / 断 Studio 桥 | 未扭转 |

**根因结论**：CPU/内存带宽容量不足——驱动全套（相机 raw 434MB/s 流 + 4 路雷达
解码）+ 全栈感知（GR3D 峰值 98%，后段**恒定 99%**）+ 多观测端（rviz×2 + Studio
桥 + 诊断探针）叠加超 12 核容量；decode 消费率 < 包率（461→1300 包/s 恶化轨迹
与观测负载无关，是感知侧持续吃满后的系统性挤压），且栈长跑内存爬升
23→30GB（+7GB，泄漏候选未定位）。

**已落库**：rcvbuf 8MB 默认值（vanjee_common.hpp，注释含证据）；组合场景
底盘双开票（bringup-combo/01）。

**正确挂载形态结论**：驱动 + 全栈 + **至多一个**观测端（rviz 或 Studio 二选一）；
栈按需裁剪（localization/planning 非观测必需时关）；内存爬升需干净形态长跑
复测确认泄漏归属。单点调度/缓冲干预均不能替代容量规划。
