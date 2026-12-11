# eqm5_camera — EQM5 7 路 GMSL 相机 ROS 2 驱动

红旗 EQM5 的 7 路 GMSL 相机（TZTEK SDK）标准 ROS 2 功能包，自
`camera_drive/demo` 的 `ros2_demo` 重构而来（迁移背景与决策见
`docs/adr/0001-*.md`）。

- **单节点与组件化双形态**（`TztekCameraNode` 既注册为 `rclcpp_components` 组件 `tztek_camera_component_node`，又保留独立可执行入口 `tztek_camera_node`，保持与下游 `pointcloud_container` 进程隔离）：
  - **线程与硬件加速模型**（2026-12-10 Orin VIC/NVJPG 改造，见 `docs/adr/0003-*.md`）：
    - **采集回调只做 `FrameGate` 限流 + 有界硬件池入槽并立即归还 V4L2 缓冲**（池满丢弃当前帧保时序，硬件路径启用 `SetSkipCpuMap(true)` 跳过 CPU 映射），**异步工作线程**完成编码/像素对齐与发布；
    - **`raw 链`（`rgb8`）**：优先探测 Orin VIC（`NvBufSurf::NvTransform`）直转 `NVBUF_COLOR_FORMAT_RGB`，硬件不支持时自动降级 VIC 输出 `BGRA` 并在发布线程经 `libyuv::ARGBToRAW` 仅做 4→3 字节对齐（无 VIC 时安全回退 CPU 两段 `libyuv`）；
    - **`compressed 链`（`jpeg`）**：在具备 `/usr/src/jetson_multimedia_api/include/NvJpegEncoder.h` 的 Orin 环境下，VIC 将采集 DMA-BUF 转为 `YUV420` 入三槽硬件池，异步编码线程直调 `NvJPEGEncoder::encodeFromFd` 完成硬件 NVJPG 编码并按实际字节直写发布消息（缺失 Multimedia API 头文件时条件编译自动回退 `libyuv + libjpegenc`）；
    - **发布消拷贝与双路径**：统一通过 `IImagePub::PublishDirect` 向最终 `std::unique_ptr`（DDS）或借用消息（Agnocast）直填载荷；`-DEQM5_AGNOCAST=ON` + `ENABLE_AGNOCAST=1` 下同步以 1:1 图像同戳通过 DDS 发布 `camera_info`。
- 话题按 Autoware 规范：`/sensing/camera/camera_0N/image/compressed`（jpeg，缺省）、
  `/sensing/camera/camera_0N/image_raw`（raw rgb8 直喂）、`.../camera_info`
- frame_id `camera_0N_optical_link`；内参硬编码于
  `include/eqm5_camera/camera_intrinsics.h`；物理身份和标定档案对应见下表
- SDK（`.so` + 头文件）vendored 于 `sdk/`（仅 aarch64 车机可用；x64 开发机
  CMake 自动跳过构建，纯逻辑自检走 `selftest.sh`）

## 相机身份与标定档案（2026-11-24 实车核对）

`camera_0N` 按实际占用的 SDK 管道顺序编号，**不等于**标定档案 `CameraN`；
换相机或重接线后须重新核对画面、内参和外参。本表依据实车画面与点云投影核对。

| 话题编号 | 实际位置 | 标定档案 | 镜头 / 畸变模型 |
|---|---|---|---|
| `camera_01` | 右环视 | Camera7 | H190XA / equidistant |
| `camera_02` | 后视 | Camera3 | H120UA / rational_polynomial |
| `camera_03` | 前环视 | Camera4 | H190XA / equidistant |
| `camera_04` | 左环视 | Camera6 | H190XA / equidistant |
| `camera_05` | 前视 30° | Camera1 | H30X / rational_polynomial |
| `camera_06` | 后环视 | Camera5 | H190XA / equidistant |
| `camera_07` | 前视 120° | Camera2 | H120UA / rational_polynomial |

七路原始分辨率均为 1920×1080。前向三台为 `camera_03/05/07`；
2026-11-24 车载台架融合链使用 `camera_07/05`，`camera_03` 鱼眼暂未入链。
记录与验证边界见 `.scratch/camera-lidar-fusion/issues/01-fusion-chain-live-bringup.md`。

## 快速上手

```bash
# 1. 一次性系统准备（设备权限 udev + tz_gpio 授权 + i2c-mux 模块；重启后持续生效）
sudo bash src/eqm5_camera/scripts/setup_env.sh

# 2. 编译（车机 aarch64；Release 必带，colcon 默认空 build type = -O0）
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release \
  --packages-select eqm5_camera && source install/setup.bash

# 3. 启动（缺省 = 旧命令 ./tztek_camera.sh ros2 223 10 的等价行为）
ros2 launch eqm5_camera camera.launch.py
ros2 launch eqm5_camera camera.launch.py format:=raw      # raw rgb8 直喂
```

旧命令对照：

| 旧（已废弃/薄壳） | 新 |
|---|---|
| `./start_all_sensors.sh` | `ros2 launch eqm5_sensors_bringup eqm5_all.launch.py` |
| `./tztek_camera.sh ros2 223 10` | `ros2 launch eqm5_camera camera.launch.py`（薄壳仍可用） |
| `./tztek_camera.sh ros2 223 10 raw` | `ros2 launch eqm5_camera camera.launch.py format:=raw` |
| `export CAMERA_STAMP_OFFSET_NS=...` | 参数 `stamp_offset_ns`（环境变量仍兼容读取） |

## 参数

| 参数 | 缺省 | 说明 |
|---|---|---|
| `mask` | `223` | 相机掩码（2^pipeid 之和；223=端口 {0,1,2,3,4,6,7}）；`<=0` 回退 0..3（旧版语义） |
| `fps_cap` | `10` | 发布帧率上限 fps（`<=0` 不限流）；只丢发布帧，采集帧率（`hb_j5dev.json` 硬件触发 `trig_fps=30`）不变 |
| `format` | `jpeg` | `jpeg`（硬件编码压缩，录包）/ `raw`（rgb8 直喂感知，带宽≈6MB/帧） |
| `config_path` | 包内 `config/hb_j5dev.json` | SDK 端口表；不再依赖 CWD |
| `stamp_offset_ns` | `0` | 时间戳常数补偿；`0` 时回退环境变量 `CAMERA_STAMP_OFFSET_NS`（标定工具 `tools/calib/calib_camera_latency.py`） |
| `qos_reliable` | `true` | 发布 QoS；`false`=best_effort（SensorDataQoS 口径） |
| `qos_depth` | `2` | 发布 QoS 队列深度 |

## 库解析与系统边界

- SDK 库**不拷 `/usr/lib`**：launch 按 `/proc/version`（jp5/jp6）把包内
  `sdk/lib`、`sdk/lib/sensorlib`、`sdk/lib/codec_so/<jp*>` 注入节点
  `LD_LIBRARY_PATH`，CMake 另在可执行文件里埋了安装树 RPATH 兜底。
- `scripts/setup_env.sh` 只管设备权限（udev 规则 + systemd oneshot）；
  旧 `camera_drive` demo（camera_demo/rtsp 等）仍走 `tztek_camera.sh`
  自带的 `/usr/lib` 拷贝逻辑，互不影响。
- 节点启动有设备权限预检：`/dev/video*` 不可写会打印 setup_env.sh 指引。

## RT 调度护航（2026-11-11 实车根治，2026-11-13 归因勘误）

旧版主线程设 `SCHED_RR 90` 后由 POSIX 默认 `PTHREAD_INHERIT_SCHED` 将实时策略
遗传给 `libgeccam` 创建的 20+ 个工作线程（静态符号审计证实 `libgeccam` 本身
不自建 RT 线程），曾导致普通进程（rear 雷达 4.2Hz / concat 1.4Hz / 负载 62-85
而 idle 仍 21%）被饿成突发式成批调度。处置（`cb8cba2`）：

- **自家线程去 RT**：节点线程默认 `SCHED_OTHER`；env
  `EQM5_CAMERA_RT_PRIO=1..99` 可恢复旧版 RT 优先级（如 `=90`）
- **`scripts/rt_demote_watchdog.sh` RT 兜底守卫**：每 2s 扫描相机进程内残余
  `SCHED_RR`/`SCHED_FIFO` 线程并降级为 `SCHED_OTHER`，防范旧二进制或外部环境
  导致的实时调度继承饿死；`camera.launch.py` **默认拉起**该守卫，设了
  `EQM5_CAMERA_RT_PRIO` 时自动退避（尊重显式 RT 选择）
- 全开形态实车验证：RR 线程 = 0，7 路相机满帧 9.7~9.9 Hz，雷达恢复
  8.3~9.1 Hz 平滑到达

## 授时门（可选前置）

单独启动相机时可让它等 INS 授时门放行（超时告警放行，不阻塞出车）：

```bash
ros2 launch eqm5_camera camera.launch.py wait_gate:=true gate_log:=/tmp/eqm5_ins.log
# gate_timeout_s:=0 立即放行（等效旧 TIMESYNC_GATE=skip）
```

`gate_log` 须是 INS 输出 tee 出来的日志——一键启动
`eqm5_sensors_bringup eqm5_all.launch.py` 已内置该编排（INS 先启 → tee → 门 → 全组件），
单独用相机时无需关心。

## raw 直喂注意事项（接 Autoware 感知）

- **DDS SharedMemory**：7 路 raw 10fps ≈ 430MB/s 回环（3 检测相机 ≈ 190MB/s），CycloneDDS 必须开启 SharedMemory。
- **禁止与解压链同跑**：启用 `format:=raw` 时须下线 Autoware 侧 `eqm5_camera_decompress`，否则两路同发 `/sensing/camera/camera_0N/image_raw` 冲突。
- **Autoware 侧对接要点**：感知 `tier4_perception_component.launch.xml` 的 `image_raw0..2` 指向 `/sensing/camera/camera_0N/image_raw`、`fusion_common.param.yaml` 开启 `point_project_to_unrectified_image: true`；若接入 rectify，`camera_info` 畸变模型按 `camera_01~03`=`rational_polynomial`（D=8）、`camera_04~07`=`equidistant`（D=4）。

## 容器与 agnocast（归档参考）

- **DDS/agnocast 双路径发布器已内置**：编译期 `-DEQM5_AGNOCAST=ON` + 运行期 `ENABLE_AGNOCAST=1` 切换（缺省纯 DDS），`CMakeLists.txt` 按 `autoware_agnocast_wrapper` 链接并将 `camera_info` 维持 1:1 同戳 DDS 发布；agnocast 触点隔离在 `src/eqm5_camera/src/agnocast_transport.hpp`。
- 容器与 agnocast 车测历史参考已归档至 `docs/archive/容器化与agnocast车测指南.md` 与 `docs/archive/device-passthrough.md`；容器内自检：`container/check_env.sh`；架构决策：`docs/adr/0002` 与 `docs/adr/0003`。

## 测试与守卫

```bash
bash src/eqm5_camera/selftest.sh    # 六段守卫：纯逻辑（掩码/端口排名/话题派生/
                                    # FrameGate/stamp offset/内参口径）+ libyuv 字节序
                                    # （aarch64）+ 节点源码语法（ROS 头）+ 集成接线
                                    # （薄壳映射/授时门/launch 结构）+ 树清洁/口径 lint，
                                    # x64 可跑，退出码即结果
```

aarch64 上 selftest 额外链接 vendored libyuv 跑 **I420ToRAW 与 ARGBToRAW 字节序守卫**
（红/蓝纯色探测帧防红蓝互换）；语法守卫同时覆盖默认路径、`EQM5_AGNOCAST_ENABLED=1`
与 `EQM5_HAS_JETSON_MMAPI=1` 桩头条件分支；若 VIC `NVBUF_COLOR_FORMAT_RGB`
探测失败，raw 链自动降级 VIC `BGRA + ARGBToRAW`（或 CPU 回退）。

## 已知事项 / 遗留

1. 物理身份已于 2026-11-24 实车核对，见“相机身份与标定档案”；换相机或重新接线后需重新核验。
2. 已废弃的 `camera_drive/demo/ros2_demo` 二进制已清理移除。
3. 上车验收清单见 `.scratch/sensor-pipeline-perf/issues/07-orin-build-and-vehicle-ab.md`（Orin 容器 `ON`/`OFF` 双路径编译与 `aarch64` `selftest.sh` 已于 2026-12-10 通过，其余实车指标待上电实测）：换相机或重接线后复核内外参；`raw 链` 记录 VIC 探测结论（`RGB` vs `BGRA`）、色差及 `tegrastats` CPU/`GR3D`；`compressed 链` 验 DMABUF JPEG 解压/同戳/`ENABLE_AGNOCAST=1` 与长稳；复核 `mask:=223` + `trigger_mode=0` 下 `camera_06/07` 实流状态。
