# 09: 相机解码链 CPU 减负——TL 重复解码去重(即时) + GPU 解码评估(降级)

**Status:** ready-for-agent（TL 去重为 config 级，上车验证即可）

**目标：** 相机 compressed 链的 5 路 OpenCV CPU 解压 @10Hz ≈ 0.7-1 核，
分两步减负——第一步零代码去重（立即可做），第二步 GPU 解码评估（已降级）。

## 2026-11-05 探针结论（二次修正版）：解码硬件引擎在, 缺公开用户态接口

- 宿主机 `libnvjpeg.so`（nvidia-l4t-multimedia 包）符号表为 jinit_*/jcopy_*
  家族——libjpeg 架构 CPU 软件解码库（NVIDIA Tegra 构建），非 GPU 解码器；
  CUDA 工具链（容器 12.6）不含 nvJPEG
- **NVJPG 硬件引擎实况（二次修正）**：Orin SoC 的 **2 个 NVJPG 引擎硬件
  在、内核驱动在且绑定**——`/sys/bus/platform/devices/{15380000,15540000}.
  nvjpg` → driver=`tegra-nvjpg`（DT: nvidia,tegra234-nvjpg），固件
  nvjpg.bin 在。**2026-11-05 早前"TZTEK 内核无驱动"的结论有误**（当时只查
  modules.builtin//proc/devices，platform 驱动不产生模块文件，绑定状态须查
  sysfs driver 符号链接）
- **缺口在用户态**：JP6 多媒体 API 官方样例 `06_jpeg_decode` 用的
  `NvJpegDecoder` 自述为 libjpeg API CPU 解码（自带 libjpeg-8b）——硬件
  引擎在 JP6 没有公开稳定的用户态解码接口（新栈 nvmedia/nvImageCodec 属
  vendor/新版本范围）
- **结论：GPU/硬件解码在本机当前栈无现成可用组件，降级为"长期评估"**；
  可评估项：NVIDIA nvImageCodec（Jetson 支持待确认）/ OpenCV CUDA 重编。
  根治仍是 raw+agnocast（票 08 upstream 路线，raw = 无需解码）

## 第一步（零代码，config 级）：TL 重复解码去重

**现状：** 5 路解码里有 2 路是重复劳动——camera_04/02 同时被检测链
（image_rect_color）与红绿灯链（image_raw）各解一次，**输出内容逐字节
相同**（同一 compressed 源、同一解码器、同一 rgb8 输出）。

**改法：** TL 链的图像输入 remap 到检测链已产出的
`/sensing/camera/camera_04|02/image_rect_color`，砍掉 2 个 TL 解压实例
→ **5→3 路解码，省 ~0.3-0.4 核 @10Hz**

- [ ] eqm5 overlay TL 组件输入 remap（camera_04/02 的 image_raw →
      image_rect_color）；顶层 wrapper TL 默认值冲突一并处理（见
      m3-autonomy-readiness 票 04）
- [ ] 上车验证红绿灯识别输出与实际灯色一致（输入同名化后理论零差异）
- [ ] tegrastats 对照解压 CPU 下降

## 第二步（长期评估）：GPU 解码

见上方探针结论——无现成组件。可选评估项：OpenCV CUDA imgcodecs（需
opencv_contrib CUDA 重编）/ NVIDIA nvImageCodec（需确认 Jetson 支持）。
真正的根治是 raw+agnocast（票 08 upstream 路线）。

## Blocked by: 无（第一步立即可做，上车验证）
