# AGENTS.md — EQM5 车端传感器驱动

红旗 EQM5 自动驾驶改装车的传感器驱动集合，**ROS 2 Humble**，目标平台为车机
NVIDIA Jetson（aarch64，JetPack 6 / R36）。所有数据按 Autoware 规范发布
（`/sensing/...`），对接 Autoware 感知/定位链路。
代码注释、文档、提交信息均为中文，请保持。

## 目录与包布局

| 路径 | 内容 | 性质 |
|---|---|---|
| `src/nebula_vanjee/` | 4×Vanjee 雷达（760 前/后、750 左/右），以太网 UDP，总 launch `vanjee_eqm5_all.launch.xml`，每台参数在 `nebula_vanjee/config/*.param.yaml` | colcon 多包（nebula_vanjee + vanjee_common/decoders/hw_interfaces） |
| `src/eqm5_ins570d/` | INS570D 组合导航，串口 `/dev/ttysWK1`，BDDB0B 私有二进制协议 | colcon 包；协议核心纯 C++17 无 ROS |
| `src/can_board_driver/` | 线控底盘 CAN（SocketCAN `can0`），0x3Ax 反馈解析 + 0x30x 控制编码 | colcon 包；报文类在 `chassis_driver/command_<hexid>.{h,cpp}`（每报文一文件） |
| `src/eqm5_vehicle_interface/` | Autoware 车辆接口桥接层：`/control/command/*` ↔ `controllon`/`controllat`、`actuator` → `/vehicle/status/*`；档位/踏板/转向映射参数化 | colcon 包；**仓库内唯一依赖 Autoware 消息层的包**（构建需源 Autoware 层，见编译节） |
| `src/ars408_driver/` | Continental ARS408 前/后毫米波（官方驱动 pe_ars408_ros，can1，id_base 0x600/0x610 分址） | vendored 官方驱动 + 本地补丁（见包 README 改动清单） |
| `src/common_msgs_humble/` | 自定义消息（Controllon/Controllat/Actuator 等） | 消息包，新增 msg 放这里 |
| `camera_drive/` | 7 路 GMSL 相机（TZTEK 厂家 SDK）**原料目录**：SDK 预编译库、demo、标定工具、修改说明 | **非 ROS/colcon 包**；ROS2 发布已迁出，`tztek_camera.sh` 仅剩 SDK 旧功能 + `ros2` 分支薄壳 |
| `src/eqm5_camera/` | 7 路 GMSL 相机 ROS 2 驱动：单节点发布 `/sensing/camera/camera_0N`（compressed/raw + camera_info），SDK vendored 于包内 | colcon 包；仅 aarch64 可编（x64 CMake 门控跳过）；selftest.sh 守卫 |
| `src/eqm5_sensors_bringup/` | 双 launch 编排：`eqm5_all` 完整外场编排（INS 先启 → 授时门 → camera/lidar；radar/can 默认不启需显式 :=true，`start_all_sensors.sh` 替代，ADR-0001）+ `sensors_all` 采集/录包场景（除相机/CAN，radar 默认不启，与 Autoware 栈互斥） | colcon 包（纯 launch） |
| `src/nebula_core/`、`src/diagnostic_updater/`、`src/autoware_cmake/` | nebula 框架核心 / 诊断库 / 构建基建 | 上游依赖，一般不改动 |

## 编译与测试

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release   # 在仓库根执行
source install/setup.bash
```

- **colcon 必带 `-DCMAKE_BUILD_TYPE=Release`**（2026-11-10 文档对齐审计实证：
  车机 driver/description 两树曾整树空 build type = -O0 运行，传感驱动
  全量无优化；与 2026-11-05 autoware 工作区同款坑，两树已带 Release 重编）
- 车机（Jetson）整仓编译在 `autoware-eqm5` 容器内做（宿主仓库挂载为容器内
  `/home/eqm5/driver`）：`docker exec autoware-eqm5 bash -c 'source /opt/ros/humble/setup.bash
  && cd /home/eqm5/driver && colcon build --symlink-install --cmake-args
  -DCMAKE_BUILD_TYPE=Release'`。容器内无
  `/opt/autoware`，消息层靠仓内 vendored 包（autoware_sensing_msgs /
  radar_msgs_humble / autoware_cmake），含 `eqm5_vehicle_interface` 全量可编、
  无需 skip；容器以 root 运行，`build/ install/ log/` 为 root 属主属正常，
  宿主机普通用户直编会权限拒绝
- 改协议代码后必跑无 ROS 协议自检（仅依赖 g++）：
  - `bash src/can_board_driver/selftest.sh` — 0x301 编码 + 0x303 保留位守卫
  - `bash src/eqm5_ins570d/selftest.sh` — INS 解析断言（2026-12-02 实测 183 passed / 0 failed，旧文「136 项」过时、以实测为准），退出码即结果
- INS 无硬件全链路验证：`python3 src/eqm5_ins570d/tools/pty_loopback_test.py`（PTY 虚拟串口）
- `eqm5_vehicle_interface` 构建需 Autoware 消息层：X1 `source /opt/autoware/setup.bash`
  后整仓可建；开发机先挂 `~/Code/Autoware_tools/autoware_msgs_prebuilt` 预编译层
  （AMENT_PREFIX_PATH + CMAKE_PREFIX_PATH），纯传感器环境
  `--packages-skip eqm5_vehicle_interface`
- `eqm5_camera` 仅 aarch64 车机可编（TZTEK SDK vendored 于包内，CMake 按
  `/proc/version` 选 codec）；x64 开发机 CMake 自动跳过节点构建，守卫走
  `bash src/eqm5_camera/selftest.sh`（纯逻辑 g++ 自检）；一键启动
  `ros2 launch eqm5_sensors_bringup eqm5_all.launch.py`（ADR-0001）。
  agnocast 双路径：编译 `-DEQM5_AGNOCAST=ON` + 运行 `ENABLE_AGNOCAST=1`，
  触点隔离在 `src/eqm5_camera/src/agnocast_transport.hpp`；**改门控必须清 build/eqm5_camera**
  （票 08 导出缓存坑）；车测卡见 `src/eqm5_camera/docs/容器化与agnocast车测指南.md`（ADR-0002）
- **远端并行**：本仓常有车机侧并行提交——会话开始 `git fetch` 并核对 `HEAD..origin/main`，
  push 前再 fetch（trig_fps/bringup 包/映射口径都曾并行变化，例见 2026-11-08 变基）
- **提交卫生**：提交前核对 message 与暂存文件集一一对应；vendor 二进制
  （`camera_drive/lib`）出现未提交 diff 即还原
- **push 门禁 = GitHub Actions 三包 selftest**（`.github/workflows/selftest.yml`，
  retro 2026-11-12：车端提交曾带红集成断言落库无人接住；推 main / 开 PR 即跑）
- **票面技术主张须核验**：票据/文档里"某库提供某接口"类主张，落票前必须 grep
  vendored 头文件核验（接口面以仓内 `sdk/inc` 为准，不凭记忆——2026-11-12 票 28
  教训：凭印象写"libyuv 一步直转"，提交前论证才发现接口不存在，当日判死）
- **ROS include 禁全量 glob**：`-I/opt/ros/humble/include/*` 会让 `dds/features.h`
  遮蔽 glibc `features.h` 毒化特性宏——用精确包目录（范例
  `src/eqm5_camera/scripts/syntax_check.sh`）
- 只有 nebula_vanjee 接了 colcon test（ament gtest），其余包以上述 selftest 脚本为测试手段
- **colcon 构建验证取真实退出码**：`colcon build | tail` 管道会吃掉退出码
  （2026-11-05 实训：宿主机首编假成功），验证须看 `echo
  ${PIPESTATUS[0]}` 或 colcon 的 "N packages failed" 行
- **autoware 工作区（容器 /home/autoware）单包重编必须带
  `--cmake-args -DCMAKE_BUILD_TYPE=Release`**（2026-11-05 实训：colcon
  构建类型默认空 = -O0，agnocast 回滚时漏带该参数导致 4 个生产包无优化
  运行，见 perf-headroom 票 11；重编后用 CMakeCache + `nm -D | grep
  agnocast` 双验证）

## Autoware 整机栈（容器 `autoware-eqm5`）

0.53.2 全 GPU 形态详见根 README「Autoware 整机栈」节与
`.scratch/perf-headroom/issues/17-gpu-compute-full-utilization.md`。
本节只列**改动代码时必须知道的规则与雷区**。

### 树布局与两树同步规则

- 容器内三棵树：`/home/autoware`（universe+launcher overlay）、
  `/home/eqm5/description`（fork：整机入口 `eqm5_vehicle_launch` +
  sensor_kit launch + **fork 版 `autoware_launch`**）、`/home/eqm5/driver`（本仓库）。
  宿主对应 `/home/nvidia/autoware`、`/home/nvidia/autoware_eqm5/eqm5_description`、本仓库。
- **fork 版 `autoware_launch` 覆盖 launcher 树同名包（运行时权威）**：
  `pointcloud_container.launch.py` 等文件在两树各有一份，补丁必须两树同步打
  （2026-11-07 实训：只改 launcher 树的 container 覆盖参数不生效，台架白跑）。
  两处均 symlink-install，改源码即生效。
- 入口 `autoware_eqm5.launch.xml` 已打通的实验旋钮：`use_multithread`、
  `container_package_override` / `container_executable_override`（容器实现覆盖，
  走 OpaqueFunction）、`container_prefix`（容器 gdb 前缀）、
  `use_camera_lidar_fusion`（融合链，默认 false）。默认值即生产形态，勿动。

### ⚠️ /lib OpenCV 4.8 污染（2026-11-08 roi_cluster_fusion 段错误根因）

- `/lib`（= /usr/lib）里有一整套 **OpenCV 4.8.0**（2023-08 手拷入、无 dpkg
  归属，厂商 SDK 捆绑运行时）。链接器搜索顺序 `/lib` 先于 multiarch 目录，
  **colcon 构建任何用 OpenCV 的包都会静默链到 4.8**，而 ROS 侧库是系统
  4.5d → 同进程双版本 cv 类型互传 → 堆破坏/段错误。
- 处置（2026-11-08 完成，票 18）：4.8 的**头文件、CMake config、dev 符号
  链接**三层全部隔离至 `/lib/cv48_dev_quarantine/`（include_48/、cmake_48/、
  无版本名 .so ×15），**永久隔离勿恢复**；运行时 `.so.408`/`.so.4.8.0`
  保留（`camera_drive` 的 `ros2_demo` 等厂商二进制依赖）。系统工具链已恢复
  jammy 官方 4.5.4（`find_package(OpenCV)` → 4.5.4）。
- 2026-11-08 已按此重编 32 个受污染包（清单
  `/tmp/cv408_polluted.txt`，含 image_projection_based_fusion /
  cuda_blackboard / tensorrt_yolox / TLR 全家），重编前须
  `rm -rf build/<pkg>`（CMakeCache 缓存旧 OpenCV 路径 + 中止轮次损坏态）。
- 审计命令（污染=0 为健康；**勿加 -type f**，symlink-install 下库全是软链，
  加了会假阴性 0）：
  `for f in $(find <install> -name "*.so"); do readelf -d "$f" 2>/dev/null | grep -q "libopencv_.*\.so\.408" && echo $f; done`

### 传输与 DDS

- 生产 = 调优 CycloneDDS（`/home/autoware/cyclonedds.xml`：FragmentSize
  32kB + WhcHigh 8MB）。**任何回放/台架必须
  `export CYCLONEDDS_URI=file:///home/autoware/cyclonedds.xml`**——清空回默认
  配置会把 4.8MB×10Hz×4 路的多 MB 投递塌陷到 ~2.6Hz，且带 947ms 级
  processing_time 毛刺（2026-11-07 定性：此前"concat 吞吐回归"全部是
  此诊断伪影，票 17 v27）。
- agnocast 零拷贝为文档化选项（入口 `use_agnocast` 一行），不切生产的归因
  与执行器对照（CIE vs mt 8.00 vs 8.00 持平）见票 17 v27 节。
  ENABLE_AGNOCAST=1 构建法已在票 17 固化；**cuda_blackboard 切勿带该宏重编**
  （带宏会把输出发布跌落为 GPU→host 全消息拷贝路径）。

### 台架纪律（宿主 `~/bench/` 脚本，容器内执行）

- 台架/计量脚本 **2026-11-13 起统一归置 `~/bench/`**（勿再散落 `~/` 根；
  旧票据里的 `/home/nvidia/*.sh` 路径现均在 `~/bench/` 下）：
  `bench_fullstack_053.sh`（全栈 240s 生产验证标准件）、
  `l1_sensing_replay.sh`（单链计费）、`bench_ab_v27.sh`（同日 A/B 双跑）。
- 清场 `pkill -f` 模式勿匹配自身脚本名（2026-11-07：脚本名含 "gdb" 被
  `pkill -f "[g]db"` 自杀，首版融合台架 0 字节静默死）。
- 话题探针必须排在 bag 窗口内（2026-11-08 实训：bw 探针插队把后续探针挤到
  bag 结束后，全空读数误判为栈塌；探针按 bag 相对时刻排程，hz 探针最前）。
- **复杂台架一律落成文件脚本再 `setsid bash` 执行，勿用内嵌 `bash -c`**：
  内嵌时整段脚本文本在进程 cmdline 里，任何 pkill 模式都可能自匹配
  （2026-11-07 两起静默自杀）。跨宿主/容器拷文件后 `md5sum` 双侧核对。
- 台架验证脚本必须自证前提：启动前 `ros2 pkg prefix` 关键包可达；"节点存活"
  判定要用启动后新建的 PID，勿用 pgrep（上一轮残留进程会误报 ALIVE）。
- 归因分析优先用仓内现成工具（`timesync_report.py <bag>` 等），自写探针
  是最后手段（2026-11-08：空云归因探针迭代三版未稳，离线分析一次闭合）。
- 票据里"机理推断"须标注为假设，与实测结论分行；假设未经隔离实验不得
  作为后续结论的证据链环节（2026-11-07 v27：cie 执行器假设曾被当作定论）。
- **结论必须标注成立前提**（2026-11-10 两例实训："感知推理不是 GPU 大头"
  只在检测链断粮前提下成立；"centerpoint_tiny 降型"被 onnx 字节数否决——
  变体判别看文件字节/内容，不看名字）。检测链活性判定：栈日志
  `grep -c "Fail to preprocess"`（>0 = CenterPoint 在逐帧跳过）。
- **台架检测链标准形态 = `~/bench/meter_budget.sh`**（2026-11-10 六轮
  收敛，勿再手拼）：sim_time+bag --clock+localization 开+vehicle_interface
  关+静态 map→base_link TF+合成初始位姿。缺静态 TF 时 CenterPoint 静默
  零推理（0.53 稠密化以 map 为世界系），预算基线见
  `.scratch/perf-headroom/budget-baseline-20261110.md` 三形态表。
- 单引擎 A/B 快速路径：trtexec 在容器 `/usr/src/tensorrt/bin/trtexec`
  （INT8 无范围表可建，时延有效精度无效）；nsys 入容器 =
  `docker cp /opt/nvidia/nsight-systems autoware-eqm5:/opt/nvidia/`。
- **并行会话票据撞号**（2026-11-10 实证：票 24 双会话同号）：立票前
  `ls <票据目录> | sort -n | tail -1` 核对最新号再定号。
- 容器内可 gdb（ptrace 可用）；独立进程节点用 `gdb -p <pid>` attach 捕获
  （`/tmp/bench_fusion_attach.sh` 模式），容器 launch 前缀罩不住独立节点。
- **相机驱动生产重编** = aarch64 车机容器内 `colcon build --packages-select eqm5_camera
  --cmake-args -DCMAKE_BUILD_TYPE=Release`；`cd camera_drive/demo && ./build.sh 4` 只产出
  **已废弃的 ros2_demo** 二进制（逻辑在 src/eqm5_camera，勿经此路径改生产代码——
  2026-11-12 retro：本条旧文以现在时态误导过实现路由；其历史链接坑=先 source ROS，
  GNU ld 靠 LD_LIBRARY_PATH 解析 ament 传递依赖）
- **容器内 ROS CLI 诊断三件套**（2026-11-05 实训，跳过必得假象）：①
  `CYCLONEDDS_URI=` 清空（诊断时避免生产 xml 差异干扰；2026-11-02 起
  生产 xml 绑 `lo` + `eno1`(optional)，域控离车/未接线时自动收敛 lo，
  本机发现/数据面实测无损——"只绑 eno1 时代未接线=DDS 全断"为历史
  教训，清空动作仍保留，防 env hook 指向异常配置）；
  **lo 多播已按 Autoware 官方指引开启**（2026-11-10 A/B 实测矩阵：
  4.8MB@10Hz×4/8 订阅者，速率四态全满速 10Hz 与多播无关；发布者 CPU
  多播开 5%/6% vs 关 7%/10%——纯收益但非卡顿根因级别；警告日志噪音
  归零）。**持久化已落地**（2026-11-10 宿主机 systemd 服务
  `multicast-lo.service`，enabled+success，重启不再回退）；
  **②补（2026-11-05 晚实训）：清空必须放在所有 `source .../setup.bash`
  之后**——`/opt/ros/humble` 的 env hook 会把 URI 重设回
  `file:///home/autoware/cyclonedds.xml`，inline 前缀
  （`CYCLONEDDS_URI= source ...`）会被覆盖，空转假象；回放态标准
  source 链 = humble → /home/autoware/install → overlay
  (/home/eqm5/description/install) → 驱动工作区 (/home/eqm5/driver/
  install，缺它 launch 报 can_board_driver not found) → 末尾 export
  CYCLONEDDS_URI=；回放参数 = `launch_sensing_driver:=false
  launch_vehicle_interface:=false use_sim_time:=true`（保留
  robot_state_publisher TF + 启用 eqm5_initial_pose_bridge 代喂零速）；
  ③ `ros2 daemon stop`（陈旧 daemon 缓存坏图）；④ 容器 `/dev` 是启动时
  快照非活绑定——宿主机后建的设备节点（如 agnocast）需 `docker exec
  -u root mknod` 补

## 架构边界

- `eqm5_ins570d` 的 `ins570d_protocol.{h,cpp}` 必须保持**无 ROS、无第三方依赖**
  （纯 C++17），ROS 壳 `ins570d_node.cpp` 只做 termios 串口 IO 与消息填充 ——
  这是 selftest.sh 能脱离 colcon 独立运行的前提
- CAN 报文编解码一律走 `chassis_driver/command_<hexid>.{h,cpp}` 的
  `UpdateData/Reset` 模式，节点层不直接拼字节
- 自定义话题类型统一用 `common_msgs_humble`，不要在驱动包内另建 msg
- `eqm5_camera` 的 `include/eqm5_camera/` 纯逻辑头（camera_naming / frame_gate /
  frame_pool / stamp_offset）必须保持**无 ROS、无第三方依赖**——这是 selftest.sh 能脱离
  colcon 独立 g++ 编译的前提（同 ins570d_protocol 惯例）
- Autoware 语义映射（档位枚举、踏板↔加速度、方向盘↔轮胎角、灯光位）一律放
  `eqm5_vehicle_interface` 桥接层，`can_board_driver` 保持厂商协议语义不动
  （ADR-0003）；桥接层 launch 默认 `rx_only:=true`，实车权威入口在
  `eqm5_vehicle_launch` 的 `vehicle_interface.launch.xml`

## ⚠️ 安全（实车相关）

`can_board_driver` 以 10ms 周期向 VCU 发真实控制帧：0x301（油门/制动/档位/EPB）、
0x302（转向）、0x303（灯/雨刮）。实车调试必须有安全员随时接管；指令看门狗
500ms（`CMD_FRESH_MS`）超时即释放执行器（No_Request）。进出自动模式为**瞬时
按钮事件**（2026-10 实车验证，模式由底盘锁存）：按下 BCM1 MainSwitch 进入；
踩刹车（VCU2 BrakePedalSt）/ CDS1 任一通道接管 Active / 按下 CancelSwitch 退出。
节点启动即"愿意自动"（发帧由看门狗把关）——上位机一发布有效指令就会发帧，
不要再假设"没按按钮就不动"。改这块代码时对字节布局的任何改动都要先过
selftest；与原版驱动并跑对比时用 `rx_only:=true`（只听不发）。

## 已知坑

- **回放台架 4× vanjee_ros_wrapper_node 启动即崩（exit -6）属良性**：无雷达
  UDP 硬件所致，bag 直喂 `pointcloud_raw_ex` 不经驱动，不影响回放链路
- **roi_cluster_fusion 段错误已修复（2026-11-08，票 18）**：根因 /lib
  OpenCV 4.8 污染（三层：头文件/CMake config/dev 链接），32 包治理重编后
  投影器初始化 ×3 成功、节点存活。融合链默认仍 false（一次出车只验一个
  变更），输出链路台架确认后回 `use_camera_lidar_fusion:=true`。
  **重编同类包时若失败报 `Could NOT find Threads`，先删该包 build/ 目录**
  （中止轮次留下的损坏构建态，非依赖问题）
- **Vanjee 760(前/后) ring 内点为方位角降序**，750(左/右)为升序——
  ring_outlier_filter 游走算法曾只认升序导致前后雷达整云剔空（票 19，
  补丁 upstream-0003）。**CPU 与 CUDA 两版均已修复**（CUDA 核
  outlier_kernels.cu 同款补角），生产 CUDA 链已恢复四雷达
  （拼接 33~36 万点/帧）。concat 匹配参数已定版 **noise_window 0.15 /
  timeout_sec 0.25**（2026-11-11 A/B：0.45=10.10Hz 但帧龄 p50 312/p90
  490ms 取旧数据，0.25 时延封顶更优；帧率缺口归因 = 760A 驱动层丢帧
  14~16%，concat 本身 99% 效率无罪；参数在 description 侧 sensor_kit
  两个 param.yaml。**2026-12-02 原「收紧 0.05」计划作废**（票 07 步 5、
  票 01 第 6 步）：rear 760A 帧周期 99.950ms（10.005Hz）相对两台 750E
  （100.000ms、完全同相）帧起始相位在 ±50ms 内匀速扫动（60s 内 −47→
  +47ms），0.05 窗容不下，理论下限约 0.10——noise_window 保持 [0.15×4]，
  两个 concat 参数文件数值均不动；use_sensor_time 三台已翻转，
  见下「雷达打戳」条）

- **INS 波特率两档并存**：预期 63B 帧@150Hz@115200，但既有参考链路按 230400
  部署；两档都做成了 launch 参数，以 `tools/capture_verify.py` 抓包实测为准。
  **2026-10/11 抓包实测口径：实机 88B@100Hz@115200（tow 每帧整 40 tick）**，
  150Hz 预期作废；帧率判读以 tow 步进为准
- **INS 毒帧门**：串口链路偶发字节损伤会产生 XOR 仍通过、内容爆表的帧
  （2026-11-04 实证：曾发布 alt=149 万 m、week=327793 打穿授时步进）。
  协议层 L1 值域门 + L2 连续性门拒收计数，节点层 L3 戳跳变守卫保护主机钟；
  链路统计 `implausible` 持续增长 = 链路劣化信号，排查清单见
  `.scratch/ins-poison-frames/`。改门限/门逻辑必跑 selftest（T10~T13 真实毒帧回归）；
  抓包异常值定位用 `tools/analyze_values.py`（值域分布/跳变/L1 口径复核）
- 相机话题名已随 `eqm5_camera` 定型：`/sensing/camera/camera_0N/image/compressed`、
  `.../image_raw`、`.../camera_info`（口径见根 `GLOSSARY.md` 与包 README）；
  legacy 差异记录在 `camera_drive_ros2_修改说明.md`
- **camera_0N 物理安装对应未终验**：编号口径已由上车清单票③定版（端口序，
  权威 = hb_j5dev.json port 表，**口径权威文件 = `.scratch/vehicle-trip-20261106-checklist.md` §③**）；
  物理安装对应以出图实景终验收口（包 README 验收清单）
- `tztek_camera.sh` 的 demo/rtsp/diag 等旧分支仍用 sudo（拷解码库到 `/usr/lib`、
  设备节点授权）；`ros2` 分支已降级薄壳转发 `ros2 launch eqm5_camera`，设备权限由
  `src/eqm5_camera/scripts/setup_env.sh` 一次性安装（udev + systemd），不再每次 sudo
- `camera_drive/demo` 的 frame_id 修复、camera_info 补齐等定制记录在
  `camera_drive/camera_drive_ros2_修改说明.md`；`demo/ros2_demo` 二进制已废弃
  （逻辑在 src/eqm5_camera），保留待上车确认后删除
- **授时编排**（时基权威见 `docs/ins570d-授时与时基统一方案.md` §6/§7；ADR-0001）：
  `ros2 launch eqm5_sensors_bringup eqm5_all.launch.py` 内置编排——INS 先启（输出 tee 到
  `/tmp/eqm5_ins.log` 供门监看）→ 授时门放行 → camera/lidar/radar/can。
  **2026-12-02 票 07 步 1 起 INS 生产默认不下发步进**（`ins_sync_host_clock` 默认
  false，chrony 为系统钟唯一调节者，ADR-0004 第 4 条；节点内步进代码保留为应急
  fallback，本仓票 10）。两条非默认用法效果不同、不得混写：**数据链可用性模式**
  `ins_sync_host_clock:=false gate_timeout_s:=0`（跳过授时门直接放行，不步进）；
  **应急恢复步进** `ins_sync_host_clock:=true`（保授时门，须先停其余传感器防跨步进）。
  门判据默认看 ins.log（v1 δ 收敛判据，不依赖步进行）；`TIMESYNC_GATE_SOURCE=chrony`
  切 v2 判据（GPSD/PPS 源带 `*` 放行，公网 NTP 带 `*` 不放行），默认行为不变
  （env 由门脚本自读，不经 launch）。v2 部署/验证操作手册：`docs/授时v2-部署与验证说明.md`，
  工具 `.scratch/timesync/tools/`。单测在 `src/eqm5_ins570d/tools/test_*.sh`
  （门 15 用例），改门逻辑必跑
- **雷达打戳(use_sensor_time)**：**现行 = left/right/rear 三台已切设备采集时戳**
  （2026-12-02 用户授权翻转，票 07 步 4：三份 yaml `use_sensor_time: true` +
  不配置 offset——GM utc_offset 0 下雷达原生输出 UTC，2026-12-02 14:10 实证)；front 仍 false——疑似故障、未上电、无自身证据，
  恢复后先只读核对其设备侧 utc_offset 再单独翻转。回滚 = 三份 yaml 改回 false
  并删 offset 行，重启驱动即生效，symlink-install）；**代码能力 2026-12-02 已落地
  （票 07 步 2）**——
  `decoder.timestamp_offset_sec` 可用（默认 0.0，语义是 PTP/TAI→UTC 的时间尺度换算、
  非拟合补偿；GM 声明 utc_offset 0（2026-12-02 14:10 起）时雷达原生输出 UTC、不配置；仅 GM 声明回到 37 时取 -37.0
  （760A 设备侧 UTC偏移值须为 0））、metadata 带 clock_source，wrapper 对 clock_source≠3 按 5s 节流告警
  （use_sensor_time=true 时 ERROR，否则 WARN，与打戳开关解耦）。**时间尺度合理性门
  （2026-12-02 加固）**：use_sensor_time=true 时换算后帧时戳与主机钟相差超 5 秒
  即 5s 节流 ERROR（常量 `VANJEE_STAMP_SCALE_GATE_NS`，两版 wrapper 共用，
  grep "time scale gate" 排障；只报不纠正、不回退、不丢帧）。失锁判据：
  clock_source 节流告警 + autoware_eqm5 仓 `eqm5_time_sync/ptp_gm/run_probe.sh`
  复核（时钟源=3 占比与包钟斜率）。未同步时打开会把自由晶振漂移带进戳。
  帧相位注意：rear 760A 帧周期 99.950ms 相对 750E（100.000ms、同相）帧起始
  相位 ±50ms 匀速扫动——PTP 锁钟不锁扫描相位，非时戳错误；源间离散度判据
  对 rear 天然受此制约（autoware_eqm5 仓票 07 Comments「帧网格相位」条）
- **相机时间戳补偿**：eqm5_camera 参数 `stamp_offset_ns`（0 时回退环境变量
  `CAMERA_STAMP_OFFSET_NS`，默认 0）；标定工具
  `camera_drive/tools/calib_camera_latency.py`，参考值与未竟上车项在票 03
- **ARS408 官方驱动门控**：`pe_ars408_ros` 要求先收到 0x201 RadarState 才发布
  目标（`/sensing/radar/*/objects`）；candump 有 0x60x 无话题时先查 0x201。
  id_base 分址（0x600/0x610）与 DLC 容差是本地补丁，改解析器必跑
  `bash src/ars408_driver/selftest.sh`
- **录包 δ 报告**：`python3 src/eqm5_ins570d/tools/timesync_report.py <包目录>`
  一键出全传感器对齐报告（lidar/相机/毫米波 vs IMU + 漂移率）；旧
  `timesync_check.py` 仅 lidar−IMU 快检，口径一致
- 硬件接口约定：雷达网段 192.168.10.0/24（主机 `eno1`=192.168.10.88，UDP 端口
  2001/3001/4001/5001）；INS 串口 `/dev/ttysWK1`；底盘 `can0`@500 kbit/s；
  相机 `/dev/video*`
- **TZTEK 定制内核的 DKMS 模块编译**：车机运行内核是 TZTEK 定制版
  （`/proc/version` 含 `tztek_version`），与 apt 升级的 NVIDIA 官方内核
  **版本字符串相同但符号 CRC/结构体布局不同**。任何 DKMS 第三方模块必须：
  ①用 TZTEK symvers（`/opt/tztek/tztek-jetson-firmware-kernel-dtb-source/
  Module.symvers`）换入头文件包 `3rdparty/canonical/linux-jammy/kernel-source/`
  子树的 `Module.symvers`；②按 TZTEK 运行内核 config（`/proc/config.gz`，
  已备份 `~/tztek_kernel.config`）在子树里 `make syncconfig` 重生成
  autoconf.h——**只换 symvers 不对齐 config 会静默产生内存破坏**
  （device_create 失败即症状，2026-11-05 agnocast 实证）。参考
  `~/bench/fix_agnocast_v2.sh` 与零拷贝票 08
- **`autoware_agnocast_wrapper` 构建规则（2026-11-05 实训）**：本 checkout
  的 agnocast 支持只有半套（感知侧订阅 wrapper 齐全，传感侧发布方缺失），
  ENABLE_AGNOCAST=1 重编下游会产生 agnocast-only 输入订阅 → 感知点云链
  静默断粮（已回滚）。规则：① `autoware_agnocast_wrapper` 包**必须带
  ENABLE_AGNOCAST=1 编**（其头文件无条件包含 agnocast.hpp，而 agnocastlib
  导出依赖由 wrapper 构建时 env 门控——无 env 编会导致下游缺头文件路径
  编译失败）；② 4 个下游包（cuda_pointcloud_preprocessor/shape_estimation/
  detected_object_feature_remover/raindrop_cluster_filter）**只能无 env
  编**（DDS 行为）；③ wrapper 重编后下游须清 cmake 缓存再编（导出变化
  不会触发下游重新 configure）
- `src/eqm5_ins570d/README.md` 引用的 `asensing_ros_driver/` 协议表在本仓库
  **之外**；仓库内协议权威以 `ins570d_protocol.h` 的注释为准
- 在 `set -u` 的脚本里 source ROS setup.bash 前需临时 `set +u`（见
  start_all_sensors.sh 退役前的 source_ros 惯例）
- `build/ install/ log/ sensor_logs/` 均为产物且已 gitignore，不要提交

## 必读文档

- 根 `README.md` — 硬件配置表、全部话题/频率速查、常见问题排查
- `src/eqm5_ins570d/README.md` — BDDB0B 协议字段表、63/88B 帧判定差异说明
- `src/eqm5_vehicle_interface/README.md` — 桥接层数据流、双层看门狗、M3 前上车验收清单与待补项
- `src/eqm5_camera/README.md` — 相机包参数表、库解析边界、授时门用法、上车验收清单
- `camera_drive/camera_drive_ros2_修改说明.md` — 相机话题名/frame_id/camera_info 定制与遗留问题（ROS2 部分已迁至 src/eqm5_camera）

## Agent skills

### Issue tracker

Issue 用本地 markdown 跟踪：`.scratch/<feature>/` 目录，每 ticket 一个文件（不走 GitHub Issues）。见 `docs/agents/issue-tracker.md`。

### Triage labels

五个默认角色标签（needs-triage / needs-info / ready-for-agent / ready-for-human / wontfix）。见 `docs/agents/triage-labels.md`。

### Domain docs

单上下文：根 `GLOSSARY.md` + `docs/adr/`（按需惰性创建）。见 `docs/agents/domain.md`。
