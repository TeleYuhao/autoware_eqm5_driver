# 07: Orin 车机 Release 全量编译与实车双链/A-B 综合验收

**What to build:** 在目标平台 Orin 容器内以 `-DCMAKE_BUILD_TYPE=Release`（并覆测 `-DEQM5_AGNOCAST=ON` 双路径构建）完成 `nebula_vanjee` 与 `eqm5_camera` 全量编译与实车综合验收，收齐性能、像素正确性与稳定性定量基线并回写验收记录。

**Blocked by:** 02: 万集四路雷达合入独立多线程组件容器、默认裁剪冗余话题并补全进程内订阅门控, 03: 消除万集 vanjee_points 发布路径双重整云拷贝, 05: 相机 raw 链 Orin VIC 硬件色彩转换与 BGRA → rgb8 自动降级, 06: 相机 compressed 链 Orin VIC 预处理与 NvJPEGEncoder::encodeFromFd 全硬件 DMA-BUF 编码

**Status:** ready-for-agent

- [ ] Orin 容器内 `Release` 编译命中真实 JetPack Multimedia API 头文件并全绿，运行 `bash src/eqm5_camera/selftest.sh`（含 `aarch64` `libyuv` 字节序守卫）全部通过
- [ ] 万集单容器（`component_container_mt`）vs 旧四进程实测：`tegrastats` CPU/RSS 对比记录在案，四路 `pointcloud_raw_ex` 稳态 ~10 Hz，ROS 图中默认无 `pointcloud_raw` 与 `vanjee_packets`，Ctrl-C 停机快速干净
- [ ] 相机 `raw 链` 记录 VIC 探测结论（直出 `RGB` 或降级 `BGRA + ARGBToRAW`）及与原 CPU 输出的像素色差对照，确认 7 路（或当前实流路）CPU 占用显著下降且不挤占 GR3D
- [ ] 相机 `compressed 链` 验证 DMABUF JPEG 编码输出可正常解压且帧时间戳对齐无错位、长时间稳态无停帧；启用 `ENABLE_AGNOCAST=1` 时 `camera_info` 与图像 1:1 同戳存在；实车复核 `mask:=223` + `trigger_mode=0` 下 `camera_06/07` 实流状态
