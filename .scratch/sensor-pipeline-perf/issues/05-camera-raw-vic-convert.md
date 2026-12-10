# 05: 相机 raw 链 Orin VIC 硬件色彩转换与 BGRA → rgb8 自动降级

**What to build:** 改造相机 `raw 链` 管理器消费采集回调透传的 DMA-BUF 文件描述符：在采集回调内经过 `FrameGate` 限流放行后，从预分配的硬件表面池取空闲槽，同步调用 Orin 独立 2D 引擎 VIC（`NvBufSurf::NvTransform`，零占 GR3D）完成色彩转换入槽并立即归还 V4L2 双缓冲（硬件路径跳过对采集缓冲的无用 CPU 映射同步）；异步发布线程将结果直写进发布器提供的输出消息缓冲发布 `rgb8`。初始化阶段优先探测 VIC 直出 24-bit `RGB`；若硬件不支持，自动降级为 VIC 输出 `BGRA` 并在异步发布线程调用 `libyuv::ARGBToRAW` 仅做四到三字节对齐（若 VIC 初始化整体失败则安全回退现有 CPU 两段 `libyuv` 转换），始终保持消费端 `rgb8` 契约不变。

**Blocked by:** 04: 相机节点组件化、RT 兜底守卫勘误、发布直填消拷贝及 Agnocast camera_info 补全

**Status:** ready-for-agent

- [x] 在自检像素字节序守卫中新增对 `ARGBToRAW`（`BGRA → rgb8`）的红/蓝纯色探测，确保在 `aarch64` 运行时无红蓝通道互换（x86_64 已通过 `-fsyntax-only` 守卫，`aarch64` 链接实跑顺延至票 07 上车验收）
- [x] 采集回调仅在 `FrameGate` 放行且槽位空闲时触发 VIC 硬件转换并随后立即归还 V4L2 缓冲；池满时丢弃当前帧保时序且不反压 V4L2（纯逻辑 143/143 已覆盖；Orin 实机 VIC/BGRA 探测顺延至票 07）
- [ ] `bash src/eqm5_camera/selftest.sh`（含 `x86_64` ROS 语法守卫与纯逻辑）全部通过，且条件与回退分支不破坏 x64 构建跳过规则（注：C++ 源码未再改动前 `syntax_check.sh` 已含 `EQM5_AGNOCAST_ENABLED=1` 全通过；最后修改 `test_integration.sh`/`selftest.sh` 后沙盒内纯逻辑 143/143、A/B/D 集成与静态 Python 断言通过，`/opt/ros/humble` 越沙盒全量复跑因权限超时未在本地执行，待合并前复跑确认）
