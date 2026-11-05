# 09: CUDA nvJPEG GPU 解码替代 OpenCV CPU 解压——省 ~1 核的独立路径

**Status:** ready-for-agent（首个任务 = 可行性探针，宿主机可做，无 sudo）

**目标：** 相机 compressed 链的 5 路 OpenCV CPU 解压（检测 3 路 + TL 2 路，
1080p @10Hz）≈ **1 核 CPU**，换成 GPU 解码（CUDA nvJPEG）回收。链路结构
与带宽完全不动（compressed 15MB/s 保持），与 raw+agnocast 路线（需
upstream，票 08）互斥不冲突——本票是**见效快的 B 计划**。

## 事实基础（2026-11-05 实查）

- 宿主机 `/usr/lib/aarch64-linux-gnu/nvidia/libnvjpeg.so` 存在（nvidia-l4t
  deb 系列带入，归属包待 dpkg -S 确认）
- **容器 CUDA 12.6 无 libnvjpeg**（Jetson CUDA 工具链不含 nvJPEG）
- TZTEK 内核无 nvjpg 硬件引擎驱动（票 08 实测）——libnvjpeg 若是硬件引擎
  前端则同样死路；若是 CUDA 核解码模式则可行
- 当前解压成本基线：15Hz 时 3 路 ≈ 1+ 核（厂商文档自述）；10Hz 后 5 实例
  ≈ 0.7-1 核

## Scope

- [ ] **可行性探针（本票第一步）**：宿主机写最小 nvJPEG 解码程序
      （dlopen libnvjpeg + nvjpegCreate + 解码一张测试 JPEG），验证能否
      在无 nvjpg 内核驱动条件下工作；`dpkg -S` 确认库归属与文档
- [ ] 若可行：容器侧访问方案（库拷入容器/挂载 + CUDA 版本兼容性）
- [ ] 改造 `eqm5_camera_decompress` 节点：OpenCV imdecode → nvJPEG API
      （注意输出格式 NV12/YUV → rgb8 的转换路径与成本）
- [ ] 上车对比：tegrastats 前后 CPU 占用（预期回收 ~0.7-1 核）+ 解码
      时延无退化（GPU 排队风险）
- [ ] 若探针失败：关票并在票 08 记录，相机链 CPU 优化只剩 raw+agnocast 路

## 风险

- Jetson CUDA nvJPEG 可用性未知（数据中心 CUDA 与 Tegra CUDA 功能集不同）
- 解码搬到 GPU = GPU 负载增加（与感知推理争用）——收益实为"CPU 换 GPU"，
  8 核 CPU 紧张而 GPU 相对有余时才是正收益（tegrastats 数据佐证）
- NVJPG 硬件引擎模式需要 TZTEK 提供带驱动的内核（长线，厂商沟通项）

## Blocked by: 无（探针立即可做）
