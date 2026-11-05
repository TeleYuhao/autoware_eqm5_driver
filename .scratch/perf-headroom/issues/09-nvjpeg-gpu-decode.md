# 09: 相机解码链 CPU 减负——TL 重复解码去重(即时) + 硬件解码评估(降级)

**Status:** ready-for-agent（TL 去重为 config 级，上车验证即可）

**目标：** 相机 compressed 链的 5 路 OpenCV CPU 解压 @10Hz ≈ 0.7-1 核，
分两步减负——第一步零代码去重（立即可做），第二步硬件解码评估（已降级）。

## 2026-11-05 探针结论（三次修正版）：第四层 API 存在且样例本机跑通, 但开销超标为负收益

四层证据链：硬件引擎✓ 内核驱动✓ 固件✓ **用户态 API 在**（"缺用户态 API"
的绝对化结论再次修正）：

- **libnvjpeg.so 可用，官方样例本机编译零改动跑通**：`06_jpeg_decode`
  链接 `-lnvjpeg`（Rules.mk），两种模式 50/10 次解码全绿。它**不是纯 CPU
  库**：NEEDED 依赖 libnvrm_host1x（host1x 命令流——NVJPG 引擎通道机制）+
  libnvvic（VIC 硬件做 YUV→RGB）+ libnvrm_mem/surface（硬件缓冲）；
  libjpeg-8b 头文件内含 `jpeg_tegra_mgr` Tegra 加速结构；
  decodeToFd 用 `cinfo.pVendor_buf` 挂 vendor 硬件路径。
  **早前"符号表 jinit_*/jcopy_ = 纯 CPU"判断方法有误**——符号名是 libjpeg
  ABI 结构，不是实现位置的证据；库的性质要看 NEEDED 依赖链
- **NvMedia IJPD 全套导出在本机**：libnvmedia.so 前端 + libnvmedia_ijpd_sci.so
  后端导出 NvMediaIJPDCreate/Render/RenderYUV/Resize + NvSciBuf/NvSciSync
  全套——但 **nvmedia 头文件本机不存在**（/usr/include 与 multimedia API
  树均无），直接集成需先取头文件
- **GStreamer nvjpegdec**：TZTEK 镜像未装 nvidia-l4t-gstreamer（gst-inspect
  查无此元素，只有 Ubuntu 原生插件；plugins-bad 为 Ubuntu 1.20.3 原版）；
  但 NVIDIA r36.4 apt 源已配置，`nvidia-l4t-gstreamer 36.4.7` 可直接 apt
  安装 → 装完半天可测
- **nvImageCodec**：宿主机/容器均无，jetson 源也无该包，需外部获取验证
- 考据修正：06_jpeg_decode 走 **libjpeg ABI → libnvjpeg**，非 NvMedia IJPD
  （Makefile `-lnvjpeg` 实证；NVIDIA 2016-2024 原版样例，非 TZTEK 替换）
- **NVJPG 硬件引擎实况（二次修正维持）**：Orin SoC 的 2 个 NVJPG 引擎
  硬件在、内核驱动在且绑定（`/sys/bus/platform/devices/{15380000,15540000}.
  nvjpg` → driver=tegra-nvjpg）。platform 驱动不产生模块文件，绑定状态须查
  sysfs driver 符号链接，勿只查 modules.builtin//proc/devices

**实测基准（~/nvjpeg_test，PIL=libjpeg-turbo 纯 CPU 基线 vs 官方样例）**：

| 图像 | PIL CPU | libnvjpeg fd (user+sys) | wall |
|---|---|---|---|
| 1080p（1.3MB jpg） | 22.8ms/帧 | 2.5+60 ≈ 62.5ms | 68ms |
| 12MP（6.2MB jpg） | 120ms/帧 | 8+81 ≈ 89ms | 119ms |

- user 时间极小 + sys 随尺寸缓增（60→81ms）→ 像素活不在 CPU（hw 特征
  成立），但**内核侧机制开销 ~60-80ms/帧吃掉全部硬件收益**
- 换算 5 路相机@10Hz：CPU 解码 ≈1.1 核 → libnvjpeg 路径 ≈3.1 核 =
  **负收益约 -2 核**（除非缓冲池化消掉每帧机制开销，属自研集成）
- tegrastats（Orin JP6）无 NVJPG 字段，引擎占用不可直接观测；结论以
  CPU 计费为准（计费口径恰是我们要优化的东西）

**2026-11-05 晚：出路 1/4 已实测，路线定案关闭**：

- nvidia-l4t-gstreamer 已装：nvjpegdec 元素在（2014 年 v1.2.3 私有插件），
  但实测**不产帧**（"no valid frames found"，GST_DEBUG=5 无任何 decode
  日志）；且其链接后端仍是同一 libnvjpeg.so（非独立 NvMedia 后端）——
  即便能跑也无新收益。插件判定不可用；nvvidconv 不支持系统内存输出
- 并发判别（单进程 100 帧 vs 4 进程×25 帧）：聚合吞吐 2.6×（硬件引擎
  确在并行工作），但**每帧 CPU 60.5ms → 94ms**（sys 内核侧串行化）——
  5 路@10Hz 多相机场景机制开销更恶化，硬件路径对相机负载绝对负收益
- **定案：本机栈上 JPEG 硬件解码全路线 CPU 负收益（单路已 3×差），关闭**。
  引擎/驱动/固件全在，但每帧 ~60-90ms sys 机制开销高于它替代的 CPU 解码
  （~21ms）。可能根源在 TZTEK 内核/驱动构建差异（stock JP6 或有不同），
  属 vendor 提供范畴。复现资产：~/nvjpeg_test/（96MB 样例工程，可删）
- 唯一正收益路线不变：raw+agnocast（票 08）——raw 流根本不需要解码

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

## 第二步（长期评估）：硬件解码

见上方探针结论与出路排序——API 在、样例通，但现成路径开销超标；
近期 CPU 减负仍走第一步 TL 去重。根治不变：raw+agnocast（票 08
upstream 路线，raw = 无需解码）。

## Blocked by: 无（第一步立即可做，上车验证；第二步已定案关闭）
