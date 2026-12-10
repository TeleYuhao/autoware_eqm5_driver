# AGENTS.md — EQM5 车端传感器驱动

红旗 EQM5 自动驾驶改装车的传感器驱动集合（**ROS 2 Humble**，目标平台 NVIDIA Jetson aarch64 / JetPack 6 R36），按 Autoware 规范发布 `/sensing/...`。代码注释、文档、提交信息均为中文。

## 目录与包布局

| 路径 | 内容 | 性质 |
|---|---|---|
| `src/nebula_vanjee/` | 4× Vanjee 雷达（760 前/后、750 左/右），以太网 UDP | colcon 多包（`nebula_vanjee` + `vanjee_common/decoders/hw_interfaces`） |
| `src/eqm5_ins570d/` | INS570D 组合导航（`/dev/ttysWK1`，BDDB0B 协议） | colcon 包；协议核心纯 C++17 无 ROS |
| `src/can_board_driver/` | 线控底盘 CAN（SocketCAN `can0`），0x3Ax 反馈 + 0x30x 控制 | colcon 包；报文类在 `chassis_driver/command_<hexid>.{h,cpp}` |
| `src/eqm5_vehicle_interface/` | Autoware 车辆接口桥接层 | colcon 包；**唯一依赖 Autoware 消息层** |
| `src/ars408_driver/` | Continental ARS408 前/后毫米波（`pe_ars408_ros`，can1，0x600/0x610） | vendored 官方驱动 + 本地补丁（见包 README） |
| `src/eqm5_camera/` | 7 路 GMSL 相机单节点 ROS 2 驱动（SDK vendored） | colcon 包；仅 aarch64 编译节点，x64 自动跳过 |
| `src/eqm5_sensors_bringup/` | 启动编排：`eqm5_all` / `eqm5_all_rgb8` / `sensors_all` | colcon 包（纯 launch，ADR-0001） |
| `src/common_msgs_humble/` | 自定义消息（Controllon/Controllat/Actuator 等） | 消息包，新增 msg 放此 |
| `tools/` | 运维 `ops/`、诊断 `diag/`、标定 `calib/` | 独立工具脚本 |
| `camera_drive/` | TZTEK 厂家 SDK 示例与 `tztek_camera.sh`（`ros2` 分支为薄壳） | 非 ROS 包；ROS 2 发布已迁至 `src/eqm5_camera` |
| `src/nebula_core/`、`diagnostic_updater/`、`autoware_cmake/` | 上游依赖与构建基建 | 一般不改动 |

## 编译、测试与提交卫生

- **必带 `-DCMAKE_BUILD_TYPE=Release`**：`colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release`（驱动/description/autoware 三树同此规则；改门控开关如 `EQM5_AGNOCAST` 前必须先 `rm -rf build/<pkg>`）。
- **验证真退出码**：勿用 `colcon build | tail` 吞退出码，须检查 `${PIPESTATUS[0]}` 或 `"N packages failed"`。
- **Jetson 容器内整仓编译**：宿主机普通用户勿直编（`build/install/log` 属主为 root），在 `autoware-eqm5` 容器内执行（仓内自带 vendored 消息包，`eqm5_vehicle_interface` 无需 skip）。
- **开发机编 `eqm5_vehicle_interface`**：先挂 `~/Code/Autoware_tools/autoware_msgs_prebuilt` 到 `AMENT_PREFIX_PATH`/`CMAKE_PREFIX_PATH`；纯传感器环境用 `--packages-skip eqm5_vehicle_interface`。
- **无 ROS 自检（仅 `nebula_vanjee` 接了 `colcon test`）**：
  - `bash src/can_board_driver/selftest.sh` / `bash src/ars408_driver/selftest.sh`
  - `bash src/eqm5_ins570d/selftest.sh`（183 项）+ `python3 src/eqm5_ins570d/tools/pty_loopback_test.py` + `src/eqm5_ins570d/tools/test_*.sh`
  - `bash src/eqm5_camera/selftest.sh`（纯逻辑 + 语法 + 集成接线；libyuv 字节序在 aarch64 跑）
- **Push 门禁**：`.github/workflows/selftest.yml` 在 `ros:humble-ros-base` 自动跑 `can` / `ins` / `camera` 三包 selftest。
- **ROS include 禁全量 glob**：`-I/opt/ros/humble/include/*` 会让 `dds/features.h` 毒化 glibc，须写精确包目录（见 `src/eqm5_camera/scripts/syntax_check.sh`）。
- **协同与核验**：会话开始与 push 前先 `git fetch` 核对 `HEAD..origin/main`；不提交 `build/ install/ log/ sensor_logs/`；`camera_drive/{lib,cfg}` 出现意外 diff 即还原；文档或票据声明外部库接口前必须 grep 仓内 `sdk/inc` 实证；`set -u` 脚本 source ROS 前须临时 `set +u`。

## 架构边界

- `eqm5_ins570d` 的 `ins570d_protocol.{h,cpp}` 与 `eqm5_camera/include/eqm5_camera/` 纯逻辑头必须保持**无 ROS、无第三方依赖**（`selftest.sh` 独立编译前提）。
- CAN 报文编解码统一走 `chassis_driver/command_<hexid>.{h,cpp}` 的 `UpdateData/Reset`；自定义消息统一放 `common_msgs_humble`。
- Autoware 语义映射全归 `eqm5_vehicle_interface`，`can_board_driver` 保留厂商语义（ADR-0003）；实车权威入口在 `eqm5_vehicle_launch/vehicle_interface.launch.xml`，驱动仓 launch 默认 `rx_only:=true`。

## ⚠️ 安全（实车相关）

`can_board_driver` 以 10ms 周期向 VCU 发真实控制帧（0x301/0x302/0x303），看门狗 `CMD_FRESH_MS=500ms` 超时释放执行器。进出自动模式为瞬时按钮事件（BCM1 MainSwitch 进；刹车 / CDS1 / CancelSwitch 退），**节点启动即愿意自动，上位机一发有效指令即输出控制帧**。实车调试须安全员全程在位，改字节布局必过 selftest，并跑对比时用 `rx_only:=true`。

## Autoware 整机栈与台架规范（容器 `autoware-eqm5`）

- **三树覆盖顺序**：`/home/autoware` < `/home/eqm5/description`（**fork 版 `autoware_launch` 为运行时权威**，`pointcloud_container.launch.py` 等补丁须两树同步）< `/home/eqm5/driver`。
- **OpenCV 4.8 隔离禁恢复**：`/lib/cv48_dev_quarantine/` 隔离了厂商 4.8.0 开发文件（仅保留 `.so.408` 运行时），勿恢复；污染审计用 `find <install> -name "*.so"`（**勿加 `-type f`**，symlink-install 全是软链）查 `readelf -d | grep libopencv_.*\.so\.408`；重编若报 `Could NOT find Threads` 先删 `build/<pkg>`。
  - **2026-11-13 车机复核：`/lib` 的 4.8 残留已整体消失**（`.so.408` 运行时与 `cv48_dev_quarantine/` 均不在，疑被 TZTEK v6.2.1 固件更新清除）——`/lib` 现无任何 OpenCV，比上条更干净；代价是 `camera_drive/ros2_demo` 等废弃厂商二进制自此无法运行（本就已废弃）。审计命令仍可用于历史核对。
  - **`/opt/opencv-cuda`（2026-11-13 装）= 4.14.0 CUDA 独立前缀**（CUDA 12.6 / arch 8.7 / cuDNN 8.9.4 DNN CUDA 后端 / contrib / Py3.10 绑定），rpath 自闭、不在任何默认搜索路径，系统 4.5.4 与 colcon 构建零影响。纪律：**严禁**把它的 lib 加进全局 `LD_LIBRARY_PATH` 或 colcon `CMAKE_PREFIX_PATH`（SONAME `.so.414` ≠ 系统 `.so.407`，混了只会响亮报错，但仍别混）；C++ 引用必须显式 `set(OpenCV_DIR /opt/opencv-cuda/lib/cmake/opencv4)`；Python 绑定按 numpy 1.21.5 编译，numpy≥2 环境勿 import。用法与自检：`/opt/opencv-cuda/README-usage.md`、`tools/verify_cuda_opencv.py`。
- **DDS 与 agnocast**：生产必须 `export CYCLONEDDS_URI=file:///home/autoware/cyclonedds.xml`（防 4.8MB×10Hz 投递塌陷；已持久化 `multicast-lo.service`）。`cuda_blackboard` **切勿带 `ENABLE_AGNOCAST=1` 重编**；`autoware_agnocast_wrapper` 自身须带该宏编而 4 个下游包禁带。
- **容器内 ROS CLI 诊断三件套**：① 在**所有 `source .../setup.bash` 之后**再 `export CYCLONEDDS_URI=`（否则 env hook 写回）；② `ros2 daemon stop`；③ 容器 `/dev` 为启动快照，宿主机后建设备节点须 `docker exec -u root mknod` 补。回放参数：`launch_sensing_driver:=false launch_vehicle_interface:=false use_sim_time:=true`。
- **台架脚本（统一在 `~/bench/`）**：`bench_fullstack_053.sh` / `l1_sensing_replay.sh` / `bench_ab_v27.sh` / `meter_budget.sh`（检测链标准态，须含静态 `map→base_link` TF）。复杂台架落独立脚本用 `setsid bash` 跑（防内嵌 `bash -c` 被 `pkill -f` 自杀），验证新建 PID 与 `ros2 pkg prefix`，优先用 `timesync_report.py` 等仓内工具；模型变体看文件字节不看名字，检测链跳过看 `grep -c "Fail to preprocess"`；结论注明成立前提、机理推断标为假设；立新票前 `ls <票据目录> | sort -n | tail -1` 防撞号。
- **TZTEK 定制内核 DKMS**：编译第三方内核模块必须同时换入 TZTEK `Module.symvers` 并用 `~/tztek_kernel.config` 执行 `make syncconfig`。

## 现行授时与已知坑

- **授时口径**（权威见 `docs/ins570d-授时与时基统一方案.md`）：生产已取消 INS 步进（`ins_sync_host_clock:=false`，`chrony` 为系统钟唯一调节者；应急步进须保门先停其余传感器）。授时门默认读 `/tmp/eqm5_ins.log`，设 `TIMESYNC_GATE_SOURCE=chrony` 切 v2 判据（仅 `GPSD`/`PPS` 带 `*` 放行），运维见 `docs/授时v2-部署与验证说明.md`。
- **雷达打戳与拼接**：GM `utc_offset=0` 下雷达原生输出 UTC，四台已全切 `use_sensor_time: true`（不配 offset；front 12-04 翻转、12-07 180s 正式窗 +4.65ppm 收口）；四雷达 yaml `publish.*` 已落配置（`aw_points/aw_points_ex/pointcloud_raw/packets/debug=false`，默认仅保留 `vanjee_points`→`pointcloud_raw_ex`，重开后仍受跨进程+进程内订阅计数门控）；驱动含 `clock_source != 3` 5s 节流告警及 5s 合理性门 `VANJEE_STAMP_SCALE_GATE_NS`。760 方位角降序、750 升序；`concat` 定版 `noise_window=0.15 / timeout_sec=0.25`（rear 99.950ms 相对 750E 100.000ms ±50ms 扫动，不再收紧 0.05）；回放台架 4× wrapper 无硬件 exit -6 属良性。
- **INS 与雷达**：实机 `88B@100Hz@115200`，改 L1/L2/L3 毒帧门必跑 selftest T10~T13；`pe_ars408_ros` 须先收 `0x201` RadarState 才出目标。**INS 掉 60Hz（相机满载后）已定因收口**：根因 = SPI 控制器 `c260000.spi` 运行时休眠致 WK2124 FIFO 溢出，车机已固化 `eqm5-spi-awake.service`（开机禁休眠），见 `docs/INS掉帧60Hz根因-SPI控制器运行时休眠.md`；"WK2124 被相机拖坏须迁原生 UART"旧说法作废（票 02 closed-unnecessary）。
- **相机**：`camera_0N` 端口序与标定档案对应**已于 2026-11-24 出图实景终验收口**（七路全错位纠偏，权威身份表 = `src/eqm5_camera/README.md`，内参行序有 `selftest` 守卫；外参行序在 description 树 `sensor_kit_calibration.yaml`）；采集缺省 `trigger_mode=0` freerun（授时链优先——硬件触发 init 会盖 CPLD 时间寄存器杀 GPRMC/PPS，垫片方案已按用户指令还原；freerun 下 camera_06/07 不出流，两难待厂家）；时间戳 `stamp_offset_ns` 默认 0，标定用 `tools/calib/calib_camera_latency.py`；生产重编仅走 `colcon build --packages-select eqm5_camera`，`tztek_camera.sh` 仅旧 demo 分支用 sudo。

## 必读文档

- [README.md](README.md) — 硬件配置、编译启动、话题频率与排障
- [docs/ins570d-授时与时基统一方案.md](docs/ins570d-授时与时基统一方案.md) & [docs/授时v2-部署与验证说明.md](docs/授时v2-部署与验证说明.md) — 全车时基架构、参数默认值与硬授时运维
- 各包说明：[eqm5_ins570d](src/eqm5_ins570d/README.md)、[eqm5_vehicle_interface](src/eqm5_vehicle_interface/README.md)、[eqm5_camera](src/eqm5_camera/README.md)、[ars408_driver](src/ars408_driver/README.md)

## Agent skills

### Issue tracker

Issue 用本地 markdown 跟踪：`.scratch/<feature>/` 目录，每 ticket 一个文件（不走 GitHub Issues）。见 `docs/agents/issue-tracker.md`。

### Triage labels

五个默认角色标签（needs-triage / needs-info / ready-for-agent / ready-for-human / wontfix）。见 `docs/agents/triage-labels.md`。

### Domain docs

单上下文：根 `GLOSSARY.md` + `docs/adr/`（按需惰性创建）。见 `docs/agents/domain.md`。
