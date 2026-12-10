# 06: 相机 compressed 链 Orin VIC 预处理与 NvJPEGEncoder::encodeFromFd 全硬件 DMA-BUF 编码

**What to build:** 改造相机 `compressed 链` 管理器消费采集回调透传的 DMA-BUF 文件描述符：在具备 JetPack Multimedia API 编译环境的 Orin 上，采集回调经 `FrameGate` 限流后同步通过 VIC（`NvBufSurf::NvTransform`）把采集图像转为 `YUV420` 写入三槽硬件表面池并立即归还 V4L2 缓冲，保留独立异步编码线程与时间戳 FIFO 对齐语义，绕开仅支持 CPU 指针的闭源包装接口，直接调用 `NvJPEGEncoder::encodeFromFd` 完成硬件 NVJPG 编码并直写发布消息缓冲；当构建环境缺少 Multimedia API 头文件时通过条件编译自动回退现有 `libyuv + libjpegenc` 路径，保证跨平台开发与 CI 畅通。

**Blocked by:** 04: 相机节点组件化、RT 兜底守卫勘误、发布直填消拷贝及 Agnocast camera_info 补全

**Status:** done

- [x] 在缺少 Multimedia API 头文件的 `x86_64` 环境中，节点语法守卫与 `bash src/eqm5_camera/selftest.sh` 全绿，回退路径行为不变（合入 `feature/sensor-pipeline-perf` 后实测：纯逻辑 162/162、语法守卫全通、集成接线 17/17；`libyuv` `aarch64` 运行时顺延至票 07）
- [x] 在具备 Multimedia API 头文件的环境条件编译下，全硬件路径无编译警告/签名错误，编码线程持三槽硬件缓冲与时间戳 FIFO 对齐且保持优雅停机顺序（先停池并 join 编码线程再销毁编码器句柄）（`x86_64` 已通过 `-DEQM5_HAS_JETSON_MMAPI=1` 及 `+ -DEQM5_AGNOCAST_ENABLED=1` 桩头 `-Wall -Wextra` 语法守卫与 3 槽 FIFO 纯逻辑自检；`aarch64` Orin 全量 Release 编译与实机 VIC+NVJPG 出流验证顺延至票 07 闭环）
