# 调查：Jetson AGX Orin iGPU 上是否存在跑在 CUDA core（SM）上的 JPEG 解码路径

- 日期：2026-11-05
- 性质：纯网络/文档调查（未安装任何包，未改系统；wheel 仅下载到 /tmp 解包检查）
- 背景：5 路 1080p JPEG@10Hz 现用 libjpeg-turbo CPU 解码 ≈21ms/帧；NVJPG 硬件路线本机实测已关闭（60–90ms/帧内核侧开销，并发恶化，gst nvjpegdec 不产帧），**无新证据不重提**
- 结论速览：**不存在（默认放弃）；仅剩一条不受支持的"强装 SBSA nvjpeg"尾巴可做 30 分钟 POC 关闭，预期失败**

---

## 1. nvImageCodec 本体（GitHub NVIDIA/nvImageCodec）

### 1.1 它是什么

NVIDIA 官方仓库（未发现 autowarefoundation 之外的实质 fork；RidgeRun 有文档性质镜像非代码 fork）：

> "The nvImageCodec is a library of accelerated codecs with unified interface. It is designed as a framework for extension modules which delivers codec plugins."

- 文档：https://docs.nvidia.com/cuda/nvimagecodec/index.html （当前版本 0.10.x 线）
- 源码：https://github.com/NVIDIA/nvImageCodec （main 分支 0.10.0.x，VERSION.txt）
- 架构：core（libnvimgcodec）+ 后端插件（extensions/*.so，运行时 dlopen，可用 `NVIMGCODEC_EXTENSIONS_PATH` 指定目录；插件注册时各自报优先级，框架按优先级 + 自动 fallback 选择）

### 1.2 后端插件全集（源码 extensions/ 目录，api.github.com 实测）

`libjpeg_turbo`、`libtiff`、`nvbmp`、`nvjpeg`、`nvjpeg2k`、`nvpnm`、`nvtiff`、`opencv`、`utils`
来源：https://api.github.com/repos/NVIDIA/nvImageCodec/contents/extensions?ref=main

### 1.3 nvjpeg 扩展内部的**三条** JPEG 解码路径（关键）

源码 `extensions/nvjpeg/nvjpeg_ext.cpp`（main 分支）：

| 插件 | nvJPEG 后端 | nvimgcode c backend kind | 注册优先级 | 执行位置 |
|---|---|---|---|---|
| `jpeg_hw_decoder_` | `NVJPEG_BACKEND_HARDWARE` | `HW_GPU_ONLY` | VERY_HIGH | **NVJPG 硬件单元**（= 本机已关闭路线） |
| `jpeg_cuda_decoder_` | `NVJPEG_BACKEND_HYBRID` / `NVJPEG_BACKEND_GPU_HYBRID` | `HYBRID_CPU_GPU` | HIGH | **GPU SM（CUDA kernel）**：HYBRID=CPU 熵编码+GPU IDCT/上采样/色彩；GPU_HYBRID=全 GPU（`DEFAULT_GPU_HYBRID_HUFFMAN_THRESHOLD = 1000*1000` 像素以上优先） |
| libjpeg_turbo_ext | — | CPU | NORMAL | **CPU**（静态链接 libjpeg-turbo，NEON SIMD，wheel 内 strings 实证 `jcgray-neon.c`/`init_simd`/`Copyright (C) 1991-2025 The libjpeg-turbo Project`） |
| opencv_ext | — | CPU | LOW | CPU |

- HW 解码器注册前必须过探测：`NvJpegHwDecoderPlugin::isPlatformSupported()` 直接试 `nvjpegCreateEx(NVJPEG_BACKEND_HARDWARE, ...)`（hw_decoder.cpp L1186-1192），失败则打日志 "HW decoder not supported by this platform. Skip."
- **整个 nvjpeg 扩展注册的前提**：dlopen 到 **CUDA 版 libnvjpeg.so** 并取到版本 ≥12.1（CUDA 12）/ ≥13.0（CUDA 13），否则打日志 "Failed to load nvJPEG library or retrieve version. Decoders and encoders will not be registered." 然后整个扩展退出（nvjpeg_ext.cpp L52-77）。
- 结论（源码级）：**CUDA-SM 执行的 JPEG 解码代码确实存在**（cuda_decoder.cpp，HYBRID/GPU_HYBRID 全是 SM kernel），但它只在"存在 CUDA nvJPEG 库"的平台上可达。

### 1.4 在 Tegra/Jetson 上它会加载哪些后端

以 tegra wheel 实物为准（见 §2）：8 个插件 .so 全部随包发行（含 libnvjpeg_ext.so），但：

- **CUDA libnvjpeg 库在 Jetson 任何渠道都不存在**：
  - JetPack 的 CUDA Toolkit for Tegra 无 nvjpeg.h / libnvjpeg.so（CUDA 版）——本机已实证（宿主 libnvjpeg.so 是 Tegra GStreamer/multimedia fork，仅服务 gst nvjpegdec，论坛佐证：https://forums.developer.nvidia.com/t/opencv-with-libnvjpeg/69949 DaneLLL："We only support libnvjpeg.so to run with gstreamer nvjpegdec/nvjpegenc and tegra_multimedia_api"）；
  - PyPI **不存在** `nvidia-nvjpeg-tegra-cu12`（https://pypi.org/pypi/nvidia-nvjpeg-tegra-cu12/json → HTTP 404，实测）；
  - nvImageCodec tegra wheel 的 METADATA **没有 nvjpeg extra**（只有 nvjpeg2k/nvtiff/all，见 §2）；
  - 对比项：`nvidia-nvjpeg2k-tegra-cu12`（nvJPEG2000）**存在**（最新 0.12.0.58）——说明"给 Tegra 发 CUDA 编解码库"是有先例的，唯独 nvJPEG 没发，与文档口径一致。
- 因此在 Orin 上的实际加载顺序必然是：
  1. `libnvjpeg_ext.so` → dlopen 系统 `libnvjpeg.so`（= Tegra fork）→ dlsym CUDA nvJPEG API 符号失败（fork 导出的是 libjpeg 兼容符号）→ **扩展不注册**；
  2. `libnvjpeg2k_ext` 只管 JPEG2000，与 JPEG 无关；
  3. JPEG 解码落到 `libjpeg_turbo_ext`（NORMAL，CPU NEON）——即 **nvImageCodec 在 AGX Orin 上 = CPU 解码，且底层还是 libjpeg-turbo，与现状同源，零收益**；
  4. 即便某天 HW 探测意外通过，走的也是 NVJPG 硬件单元 = 已关闭路线。
- 旁证（论坛，官方口径）：AGX Orin 64GB + JetPack 6.0 DP 用户实测 nvImageCodec Decoder 失败，NVIDIA 版主 DaneLLL 的 accepted answer："For now this is not supported on Jetson platforms"，并指引改用 multimedia API 的 NvJpegDecoder（= NVJPG 硬件路线，已关闭）。
  https://forums.developer.nvidia.com/t/how-to-fix-error-while-using-nvimgcodecimagecreate-function-in-nvimagecodec/288842 （2024-05 关闭；tegra wheel 首发于 2024-08-08，即该答复早于 tegra 包发行，但包内并未附带改变上述局面的 CUDA nvJPEG 库）

### 1.5 判定：Jetson iGPU 上 nvImageCodec 的 JPEG 执行位置

**CPU**（libjpeg-turbo NEON）。次选 NVJPG 硬件单元（探测通过时，= 已关闭路线）。**不会落到 GPU SM**——SM 路径需要 CUDA nvJPEG 库，而该库在 Tegra 上不发行、不支持。

---

## 2. PyPI 包验证：nvidia-nvimgcodec-tegra-cu12

来源：https://pypi.org/pypi/nvidia-nvimgcodec-tegra-cu12/json + 本地解包 wheel（sha256 校验与 PyPI 一致）

- **确认存在**。全部版本：0.3.0.5（首发 2024-08-08）→ 0.4.0.9 / 0.4.1.21 / 0.5.0.13 / 0.6.0.32 / 0.6.1.37 / 0.7.0.11 / 0.8.0.22 / 0.9.0.20 → **0.10.0.9（最新，上传 2026-11-03）**。
- `requires_python: >=3.9, <3.16`；wheel：`nvidia_nvimgcodec_tegra_cu12-0.10.0.9-py3-none-manylinux_2_28_aarch64.whl`（18,121,417 B）。
- **JetPack/CUDA 版本要求：METADATA 未声明 JetPack 版本**；包名 cu12 = CUDA 12；官方文档平台表只有一行 "aarch64-jetson: Ubuntu 22.04"（https://docs.nvidia.com/cuda/nvimagecodec/index.html），无 JetPack 最低版声明。extra 依赖也是 tegra 系 CUDA 12 包（见下）。
- **wheel 内容清单**（41 项，全部关键文件）：
  - core：`nvidia/nvimgcodec/libnvimgcodec.so.0`（3.48 MB，含 C API）
  - Python 绑定：`nvimgcodec_impl.cpython-{39,310,311,312,313,314,315}-aarch64-linux-gnu.so` ×7
  - 插件 ×8：`extensions/libjpeg_turbo_ext.so.0.10.0`（531 KB，CPU）、`libnvbmp_ext`（70 KB，CPU）、`libnvjpeg2k_ext`（2.57 MB）、**`libnvjpeg_ext`（2.83 MB）**、`libnvpnm_ext`（70 KB）、`libnvtiff_ext`（2.63 MB）、**`libopencv_ext`（7.62 MB，CPU）**、`libtiff_ext`（2.63 MB）
  - **未捆绑任何 CUDA 运行库**（无 cudart、无 CUDA libnvjpeg）；`libnvjpeg_ext.so` 的 DT_NEEDED 仅 libstdc++/libgcc/libc，nvJPEG 全部走运行时 dlopen（strings 实证目标 `libnvjpeg.so`、`libnvjpeg.so.12`，dlsym 候选 `nvjpegCreateEx/nvjpegDecodeJpegHost/nvjpegDecodeBatched...`，并含字符串 "dlopen libcuda.so failed!. Please install GPU dirver"）。
- **extras 实况**（METADATA Requires-Dist）：只有 `nvjpeg2k`（→ nvidia-nvjpeg2k-tegra-cu12 ≥0.12,<0.13）与 `nvtiff`（→ nvidia-nvtiff-tegra-cu12 ≥0.9,<0.10）；描述文本里提到的 "nvjpeg" extra **在 tegra 包中不存在**（x86 包 `nvidia-nvimgcodec-cu12` 才有，指向 CUDA nvjpeg）。
- **OpenCV 插件**：包内 `libopencv_ext` 是 nvImageCodec **调用 OpenCV CPU imgcodecs** 的后端（PRIORITY_LOW，源码 extensions/opencv/opencv_ext.cpp），不是"OpenCV 侧的 GPU 加速插件"。

---

## 3. CUDA nvJPEG 库的平台支持（官方文档）

- **CUDA 12.6 存档**（https://docs.nvidia.com/cuda/archive/12.6.0/nvjpeg/index.html ）：
  > "Platforms which support hardware accelerated JPEG decode: Windows, Linux (x86_64, PowerPC, ARM64)"
  > "Hardware accelerated JPEG decode is available on the following GPUs - A100, A30, H100."
  - 全页无 Tegra/Jetson/Orin 字样。ARM64 指服务器 SBSA（Grace/dGPU）。
- **CUDA 13.5 当前**（https://docs.nvidia.com/cuda/nvjpeg/index.html ，页眉 nvJPEG v13.5）：
  > "Hardware accelerated JPEG decode is available on the following GPUs architectures - Ampere (A100, A30), Hopper, Ada, Blackwell, Jetson Thor"
  > "Hardware accelerated JPEG encode is available on Jetson Thor, running Linux ARM64."
  - 全页 "Tegra"、"iGPU"、"Orin" 零出现；Jetson 系仅 Thor 入 HW 列表（CUDA 13 起），**Orin 从未出现在任何 nvJPEG 硬件加速列表**。
- **软件/HYBRID 路径的库发行面**：nvJPEG（CUDA 版）随 CUDA Toolkit 只在 x86_64 / ppc64le / aarch64-SBSA / Windows 发行；PyPI `nvidia-nvjpeg-cu12` 12.4.0.76 只有 `manylinux2014_x86_64`、`manylinux2014_aarch64`（SBSA）、`win_amd64` 三种 wheel（https://pypi.org/pypi/nvidia-nvjpeg-cu12/json ）——**没有 tegra 包**（见 §1.4 的 404）。JetPack 的 CUDA for Tegra 一直不含 nvJPEG（本机无 nvjpeg.h 实证 + 论坛 Drive Orin 同样无：https://forums.developer.nvidia.com/t/drive-orin-doesnt-have-nvjpeg-library/287746 ）。
- 口径提示：文档**没有一句**"nvJPEG is not supported on Tegra"的直接否定句；排除是通过"HW GPU 列表无 Orin + 库不发行 Tegra 包"两件事共同构成的，上面均已给出原文。

---

## 4. OpenCV CUDA imgcodecs 的 JPEG 后端

**前提纠偏：当前 OpenCV 主线根本不存在 CUDA JPEG 后端**，"OpenCV CUDA imgcodecs 的 JPEG 后端就是 nvJPEG" 在现版本不成立：

- `modules/imgcodecs/src/`（4.x 与 5.x 均查）：无任何 nvjpeg 文件；`grfmt_jpeg.cpp` 全文无 cuda/nvjpeg 引用（api.github.com 实测 grep）；
- `modules/imgcodecs/CMakeLists.txt`、顶层 `CMakeLists.txt`（4.x）：均无 WITH_NVJPEG / NVJPEG（实测 grep 无命中）；
- opencv_contrib 的 cudacodec 模块只做视频（NVCUVID），无图片 JPEG。
- 即："OpenCV CUDA JPEG → Jetson 不可用"的准确表述是**该功能不存在于任何平台**，而非被 Tegra 平台排除。历史上有过未合并的提议（GSoC/PR），不影响结论。

---

## 5. Orin iGPU 上 GPU JPEG 解码的公开实测

**不存在公开实测**（截至 2026-11-05 检索面：NVIDIA 官方文档、nvImageCodec README/docs、NVIDIA 开发者论坛 Discourse 检索）：

- 论坛相关主题全是安装/报错类，无性能数据：
  - 288842（AGX Orin 64GB JP6.0DP 跑 nvImageCodec Decoder 失败，官方答"Jetson 不支持"）；
  - 352719（Jetson 上 nvImageCodec 返回 65535/segfault，无官方答复、无结论）；
  - 72277（gst nvjpegdec 比 jpegdec 还慢——Tegra fork 路线慢的第三方旁证，与本机实测一致）；
- NVIDIA 官方 benchmark（nvImageCodec README、产品页）全部为 x86_64/dGPU（A100/H100 等）条件，**不得外推到 Orin**；
- 论文检索未见 Orin iGPU SM 上 nvJPEG 类解码的公开数字。

---

## 6. 结论（按"插件存在性 → CUDA 执行证据 → 才值得测性能"排序）

1. **插件存在性**：tegra wheel 确实带了 `libnvjpeg_ext.so`（含 CUDA-SM 与 HW 两类解码器代码），但该扩展的**运行前提——可 dlopen 且导出 CUDA nvJPEG API（版本 ≥12.1）的 libnvjpeg——在 JetPack 6 / Orin 的所有发行渠道都不存在**（系统内 libnvjpeg 是 Tegra fork；PyPI 无 tegra nvjpeg 包；METADATA 无 nvjpeg extra）。插件在 Orin 上注册必失败。
2. **CUDA 执行证据**：nvImageCodec 的 CUDA-SM 解码路径（HYBRID/GPU_HYBRID）代码真实存在，但文档与发行面都把它限定在 x86_64/SBSA/Windows；Orin 无库、无支持声明（论坛官方口径"not supported on Jetson platforms"）、无公开实测。nvImageCodec 在 Orin 的实际行为 = **CPU libjpeg-turbo（NEON）**，与现状同源，迁移零收益（还有 Python 绑定与优先级开销的风险）；探测通过时的另一分支 = NVJPG 硬件 = 已关闭路线。
3. **建议：放弃 nvImageCodec 路线**。它既不是新的 SM 路径（到不了 SM），也不是可用的 HW 路径（已关闭），CPU 回退又与现役方案同底。

**唯一能"翻盘"的情形与验证方式（仅描述，不执行）**：
强装 SBSA aarch64 的 CUDA nvJPEG（`pip install nvidia-nvjpeg-cu12==12.4.0.76`，manylinux2014_aarch64 wheel）给 `libnvjpeg_ext.so` 的 dlopen 喂上真正的 CUDA nvJPEG 库，使 `jpeg_cuda_decoder_`（SM 执行）注册成功。风险与预期：NVIDIA 未对 Tegra 支持该 build（SBSA=Grace/服务器栈）、未见任何公开成功报告、nvjpeg 12.4 SBSA kernel 未在 SM 8.7 验证；**预期 dlopen 能载（同为 aarch64 + CUDA 12 驱动）但属未定义行为**。若要彻底关闭这个尾巴，可在 venv 内做 ≤30 分钟 POC：
1. `python3 -m venv /tmp/poc && /tmp/poc/bin/pip install nvidia-nvimgcodec-tegra-cu12==0.10.0.9 nvidia-nvjpeg-cu12==12.4.0.76`（装在 /tmp，不进系统）；
2. 设 `NVIMGCODEC_LOG_LEVEL=TRACE` 跑官方 decode 样例，看日志是否出现 `nvJPEG version: 12.4.x`（扩展注册成功）而非 "Failed to load nvJPEG library"；
3. 若注册成功：batched 解码 5×1080p，用 `nsys`/`nvidia-smi dmon` 确认 GPU SM 占用与每帧 GPU 时间 <10ms 才算翻盘；
4. 任何一步失败或走通后仍慢，即永久关闭本议题。

---

## 附：证据来源清单

| # | 证据 | 链接 |
|---|---|---|
| 1 | nvImageCodec 官方文档（架构/平台/安装） | https://docs.nvidia.com/cuda/nvimagecodec/index.html |
| 2 | nvImageCodec 源码（extensions 目录、nvjpeg_ext.cpp、hw_decoder.cpp、cuda_decoder.cpp、opencv_ext.cpp、libjpeg_turbo_ext.cpp） | https://github.com/NVIDIA/nvImageCodec （经 api.github.com 取 main 分支） |
| 3 | PyPI tegra 包元数据 + wheel 实物解包（0.10.0.9，sha256 校验一致） | https://pypi.org/pypi/nvidia-nvimgcodec-tegra-cu12/json |
| 4 | nvidia-nvjpeg-tegra-cu12 不存在（404） | https://pypi.org/pypi/nvidia-nvjpeg-tegra-cu12/json |
| 5 | nvidia-nvjpeg-cu12 平台（x86_64/SBSA/win，无 tegra） | https://pypi.org/pypi/nvidia-nvjpeg-cu12/json |
| 6 | CUDA 12.6 nvJPEG 文档（HW GPU=A100,A30,H100） | https://docs.nvidia.com/cuda/archive/12.6.0/nvjpeg/index.html |
| 7 | CUDA 13.5 nvJPEG 文档（HW GPU 列表含 Jetson Thor，无 Orin；encode 仅 Thor） | https://docs.nvidia.com/cuda/nvjpeg/index.html |
| 8 | 论坛：nvImageCodec 在 Jetson"不支持"（官方 accepted answer） | https://forums.developer.nvidia.com/t/how-to-fix-error-while-using-nvimgcodecimagecreate-function-in-nvimagecodec/288842 |
| 9 | 论坛：Tegra libnvjpeg 仅限 gst/multimedia API | https://forums.developer.nvidia.com/t/opencv-with-libnvjpeg/69949 |
| 10 | 论坛：Drive Orin 无 nvJPEG 库 | https://forums.developer.nvidia.com/t/drive-orin-doesnt-have-nvjpeg-library/287746 |
| 11 | 论坛：gst nvjpegdec 慢于 jpegdec（第三方旁证） | https://forums.developer.nvidia.com/t/nvjpegdec-slower-then-jpegdec-in-gstreamer/72277 |
| 12 | OpenCV 4.x/5.x imgcodecs 无 nvjpeg（源码 grep） | https://github.com/opencv/opencv/tree/4.x/modules/imgcodecs/src |
| 13 | nvidia-nvjpeg2k-tegra-cu12 存在（对比项：Tegra 有 nvjpeg2000 无 nvjpeg） | https://pypi.org/pypi/nvidia-nvjpeg2k-tegra-cu12/json |
