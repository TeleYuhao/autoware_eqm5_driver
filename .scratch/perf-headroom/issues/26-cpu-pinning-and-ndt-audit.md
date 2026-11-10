# 票 26: CPU 调度硬化（绑核）+ NDT 定位算力审计（文档二轮扫描产出）

- created: 2026-11-10
- renumbered: 24→26（2026-11-10，并行会话撞号，AGENTS.md 规则）；
  台架脚本保留原名 ~/bench_pin_24.sh
- status: 台架批次完成——① 有效(生产采纳待出车) ③ 审计+建议值(待带定位验证)
  ② 判死(agnocast 变体) ④ 排队(票22 前置)
- labels: ready-for-human（①③ 的采纳动作在出车批/带定位台架）
- 来源: `~/autoware-documentation` 二轮全树扫描（2026-11-10）
  —— evaluating-real-time-performance / localization-tuning / temporal-metrics 三页

## 方向清单（排秩）

| # | 方向 | 文档依据 | 本机现状 | 动作 |
|---|---|---|---|---|
| ① | taskset 绑核（轻档调度硬化） | real-time 页"Prepare separated cores" | 从未做，全进程浮动态 | **本轮执行**：台架 A/B |
| ② | heaphook 独立上 DDS 生产路径 | real-time 页 sensing 案例（minor-faults 为最大波动源） | 仅 agnocast 路径加载（use_agnocast=0 时不生效）；独立版未构建 | 查前置（Rust 工具链），具备则 A/B |
| ③ | NDT 定位输入裁剪审计 | localization-tuning 页 cropbox/voxel 节 | **从未审计**（台架不跑定位，出车 GR3D 99% 含定位叠加） | **本轮执行**：对照文档出建议值 |
| ④ | pmu_analyzer / ros2_single_node_replayer 工具链 | real-time + temporal-metrics 页 | 未部署 | 排队（票22 INT8 验证前搭） |
| — | isolcpus/nohz_full 自定义内核 | real-time 页重档 | TZTEK 内核 | **判不做**（DKMS 教训，文档为 Intel 语境） |
| — | Zenoh | zenoh-settings 页 | Humble | **判不做**（文档自荐 Jazzy；DDS 已调优满速） |

## ① 绑核台架 A/B

- 基线 A = 票23 今日台架（21:07，同日可比，无其它变更）
- 实验组 B = 同款 bench + 栈加载后插一步 `taskset`：容器线程钉专用核段，
  家务/DDS/bag 留其余核（核段按实测簇拓扑定）
- 判据：concat/detection hz 的 min/max/std、GR3D、error 行数
- 脚本纪律：落文件 setsid、pkill 模式勿自匹配、探针时序与标准件完全一致

## ③ NDT 裁剪审计（2026-11-10 完成）

**权威值来源**：`individual_params/.../eqm5_sensor_kit/localization/ndt_scan_matcher/`
（EQM5 覆盖层）+ `autoware_localization_config`（上游 sample 层）

| 参数 | 现值 | 判定 | 说明 |
|---|---|---|---|
| cropbox x/y | ±60.0 m | 上游默认，**可试收紧 ±40** | 文档案例是反向示范（校园悬崖放大到 150m）——EQM5 城市地图特征丰富，收紧风险可控，验证盯 `nearest_voxel_transformation_likelihood`（阈 2.3）与 error_monitor |
| cropbox z | -30 ~ +50 m | **最便宜的省算力切口** | 2.5m 高的车，+50m 以上全是天空/线缆——max_z 收到 ~15m、min_z 收到 ~-5m 基本无损 |
| 输入 voxel | 3.0 m（EQM5 覆盖） | ✅ 已是激进降采样 | 不动 |
| resolution / max_iter | 2.0 m / 30 | 上游默认 | 不动（影响精度语义） |
| num_threads | 4 | 注意项 | NDT 是 OpenMP CPU 负载；若后续绑核覆盖定位容器，需把它算进核预算 |
| dynamic map radius | 150 m（lidar_radius 100 诊断用） | 与 cropbox 60 不一致 | 仅诊断口径，无害；收紧 cropbox 时顺手对齐 |

**验证路径**：台架 bench 现不跑定位（launch_localization:=false）——收紧验证需
带定位的回放台架（AGENTS.md 回放参数 + eqm5_initial_pose_bridge 喂零初值可支撑）
或实车（error_monitor + likelihood 双指标）。**不在本轮与绑核叠加**（一次一变量）。

## ② heaphook 前置（已查明）

- 宿主无 Rust，**容器内有**（/usr/bin/cargo）✅
- agnocast 版 heaphook 已构建在位
  （/home/autoware/src/middleware/external/agnocast/agnocast_heaphook/target/release/）
- agnocast_heaphook 是 tier4/heaphook 的 fork，多拦截一层 agnocast 分配 API；
  DDS-only 进程上 agnocast API 永不被调 → 理论上退化为纯 malloc 预触 hook
  （机理推断，烟测验证后再上台架）

## ① 结果（2026-11-10 台架 A/B，同日基线）

| 探针（周期统计，越小越稳） | 基线 A（全浮动） | B（容器钉 4-11，bag/家务 0-3） | 判定 |
|---|---|---|---|
| concat 点云 max | 0.487 s | **0.312 s（-36%）** | ✅ 显著 |
| concat 点云 std | 0.10743 | **0.07666（-29%）** | ✅ 显著 |
| camera_01 rect max/std | 0.423 / 0.11331 | 0.409 / 0.10788 | 小幅改善 |
| 吞吐 | 满速 | 满速 | 持平（本就满速）|
| 装载/构造异常/error | 22 / 0 / 16(良性) | 22 / 0 / 16(同款良性) | 零回归 |
| GR3D（B 轮补采） | 无基线采样 | avg 15.2% p95 96% max 99% | 突发形态，与票08 实车满载结论一致 |

**结论：绑核对最重 CPU 链（CUDA 预处理+拼接容器）削尾延迟有效，吞吐无损。**
拓扑 3簇×4核（0-3/4-7/8-11），切分干净。**生产采纳建议**：出车形态在入口
launch 或 start_all_sensors 后加同款 taskset（传感驱动留簇0，容器钉簇1+2），
随下次出车验证（一次一变量）。证据：`bench26-pin-run.log`（本票目录）。

## ② 结果（2026-11-10 台架 B2）——**判死：agnocast 变体不可独立用于 DDS 路径**

- 烟测（talker）虽过，全栈即翻车：**点云链整体断**（concat 未发布、16/22 节点）
- 死因（b_stack.log 实证）：preload 的 libagnocast_heaphook.so 有 DT_NEEDED
  libagnocast.so → 把 heaphook 构建目录里的**版本不匹配 libagnocast.so** 拖进
  全部进程 → agnocast-optional 二进制的弱引用（如 `_ZTVN8agnocast30SingleThreadedAgnocastExecutorE`、
  `agnocast_fd`，数据符号=急绑定）解析失败：
  - 4× vanjee_ros_wrapper_node exit 127（undefined symbol）
  - libcuda_pointcloud_preprocessor.so dlopen 失败 → 预处理/拼接组件全灭
- 这正是 AGENTS.md "heaphook 2.4.1 与 agnocastlib 版本须精确匹配" 警告的
  独立形态实证——**arnocast 版 heaphook 与 DDS 生产路径互斥**
- 备选（低优先）：源码构建 standalone tier4/heaphook（无 agnocast 耦合，
  容器有 cargo，需 gh-proxy 拉源码）；收益预期本就小（v27 已证传输侧非瓶颈）
- 证据：`bench26-heaphook-run.log`（本票目录）

## ④ 工具链（排队）

- pmu_analyzer / ros2_single_node_replayer 未部署；票22 INT8 验证前搭，
  centerpoint 单节点时延基线是首个用例
