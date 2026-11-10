# 感知 INT8 量化与 DLA 卸载研究(AGX Orin / JetPack 6.x / TensorRT 10.3)

- created: 2026-11-10(票 22 研究子任务)
- 目标平台: AGX Orin(JetPack 6.2, L4T R36.4.x, CUDA 12.6, TensorRT 10.3.0.30)
- 服务对象: 票 22「感知推理 INT8/DLA 切换评估」路线决策
- 证据分级标注:
  - **[S1 一手源码/文件]** 本地 Autoware 源码、本机文件取证
  - **[S2 官方文档]** NVIDIA TensorRT 官方文档原文
  - **[S3 官方 benchmark]** NVIDIA 官方仓库/教程中的实测表
  - **[S4 社区实测]** Autoware issue/PR、NVIDIA 官方论坛(含官方员工答复)
  - **[S5 推断]** 由以上证据链推导,未经本机实验隔离验证

---

## 0. 本机一手取证(S1)

写结论前先固定本机事实,后面所有建议以此为锚:

| 项 | 实测结果 | 路径/命令 |
|---|---|---|
| TensorRT | **10.3.0.30-1+cuda12.5** | `dpkg -l \| grep nvinfer`(libnvinfer 10.3.0.30) |
| L4T | R36 REVISION 4.7 | `/etc/nv_tegra_release` |
| DLA 设备 | **2 个 DLA 核在位**(`nvhost-ctrl-nvdla0/1`) | `ls /dev \| grep -i dla` |
| T4 校准表 | 4 份 EntropyV2 表已随模型 zoo 落盘,表头 **`TRT-8502-EntropyCalibration2`**(即 TRT **8.5.2** 在 T4 上用 IInt8EntropyCalibrator2 生成) | `/home/nvidia/autoware_data/tensorrt_yolox/*.EntropyV2-calibration.table` |
| 表内容本质 | 逐 tensor 一行 `层名: hex-float`,即**激活动态范围缓存**(非权重、非结构) | `head` 上述 .table 文件 |
| eqm5 生产精度 | 全链 FP16:CenterPoint `trt_precision: fp16`;TLR 整图检测器 `precision: "fp16"` + `clip_value: 6.0`;TLR 精检 `precision: fp16`;分类器 `precision: fp16` | eqm5_description 树 `autoware_perception_config/config/**`;`component_traffic_light.launch.xml`(整图检测模型 `yolox_s_car_ped_tl_detector_960_960_batch_1.onnx`) |
| yolox 粗检链 | 生产**未启用**(`use_camera_lidar_fusion` 默认 false,票 18 后一次出车只验一个变更) | `autoware_eqm5.launch.xml:37`、`component_perception.launch.xml:150` |

---

## 1. RQ1: YOLOX-s 960×960 与 CenterPoint 级模型在 AGX Orin 上 INT8 vs FP16 vs DLA

### 1.1 官方公开 benchmark 现状

- NVIDIA **没有** YOLOX 系列在 Jetson 上的官方 benchmark。论坛官方员工(AastaLLL)原话:"we don't have YOLO benchmark data"(2026-02,YOLOX-S Orin Nano 帖)。[S4]
  https://forums.developer.nvidia.com/t/329875
- CenterPoint 有官方(NVIDIA-AI-IOT/Lidar_AI_Solution 仓 CUDA-CenterPoint)nuScenes 验证集实测表。[S3]
  https://github.com/NVIDIA-AI-IOT/Lidar_AI_Solution/blob/master/CUDA-CenterPoint/README.md

### 1.2 CenterPoint(VoxelNet 骨干)Orin 实测表 [S3]

CUDA-CenterPoint,nuScenes val,Orin(FP32 体素化 + 其余 FP16,可选 INT8):

| 阶段 | 精度 | A30 (ms) | **Orin (ms)** |
|---|---|---|---|
| Voxelization | FP32 | - | 1.36 |
| 3D Backbone(稀疏卷积) | FP16 | 9.8 | **22.3** |
| RPN + Head | FP16 / INT8 | 3.8 / 2.5 | **11.3 / 7.0** |
| Decode + NMS | FP16 | 3.1 | 4.4 |
| 总计 | MIXED | 21.3 / 20.0 | **40.0 / 35.7** |

精度:MAP 57.57 / NDS 65.64(Orin FP16,与 A30 FP16 57.55/65.63 基本一致,即 FP16 无精度损失)。

要点:
- 仅把 RPN+Head 切 INT8,端到端 40.0→35.7ms(**-10.8%**);3D 稀疏卷积骨干保持 FP16(占 22.3ms/56%),INT8 化收益上限有限。
- 该数字对应"CUDA-CenterPoint 自研全 CUDA 实现";Autoware `lidar_centerpoint` 结构同族(voxel encoder + backbone+neck+head 双引擎),量级可参考,RPN+Head 段 FP16→INT8 **11.3→7.0ms(-38%)** 是对"head 引擎"最可比的数字。[S5 推断]
- 解码/CircleNMS 是 CUDA kernel(引擎外),任何量化路线都不动它。

### 1.3 YOLOX 系在 Orin 的可用数字 [S4]

- AGX Orin 上 YOLOX-x(x,非 s):**GPU INT8 4.8ms vs DLA(INT8+FP16 fallback)23.9ms**(论坛用户 trtexec 实测,官方员工确认解读,见 §3)。这是"YOLOX 类模型 DLA 延迟反向恶化"的最硬实测。[S4]
  https://forums.developer.nvidia.com/t/268507
- YOLOX-S 无 AGX Orin 官方/可靠社区基准数字(仅有 Orin Nano 640×640 FP16 ~35 FPS 推理纯耗时,离本机场景太远,不采信)。[S4]
- 结论口径:**YOLOX-s 960×960 的 INT8 收益只能本机 trtexec A/B 实测定**(票 22 台架项),文档侧只能给出方向性预期:s 960×960 是 compute-bound 卷积网,AGX Orin FP16 有充足 Tensor Core,INT8 吞吐理论上限 2×(GPU INT8 TOPS 是 FP16 FLOPS 的 2 倍),实际常落在 1.3~1.8×。[S5 推断,依据 §3 DLA 硬件口径换算]

### 1.4 精度对比侧证据

- YOLOX INT8 精度**强依赖校准算法选择**(Autoware 实证:EntropyV2 显著掉点,MinMax 稳,详见 §4);CenterPoint 级点云模型业界惯例 FP16(票 22 背景判断),官方 CUDA-CenterPoint 也只在 RPN+Head 用 INT8 且未公布 INT8 的 mAP 表(README 精度表全部为 FP16/FP32 行)。[S1+S3]

---

## 2. RQ2: T4 上校准的 EntropyV2 .table 跨架构复用到 Orin

### 2.1 校准表的本质 [S2]

TensorRT 官方《Working with Quantized Types》:
https://docs.nvidia.com/deeplearning/tensorrt/10.x.x/inference-library/work-quantized-types.html

- PTQ 三步:"Build a 32-bit engine, run it on the calibration set, and **record a histogram for each tensor** of the distribution of activation values" → "Build from the histograms a **calibration table providing a scale value for each tensor**" → 用表建 INT8 引擎。
- 所以 .table = **逐激活 tensor 的动态范围(scale)缓存**。与本机取证一致(§0:表内容就是 `层名: hex-float` 一行一条)。它**不含权重 scale**(权重范围建引擎时直接算)、不含图结构,与 tensor 名对齐复用。
- "Calibration can be slow; therefore, the output of step 2 (the calibration table) can be **cached and reused**. This is useful when building the same network multiple times **on a given platform**."

### 2.2 跨 GPU/设备复用的官方口径 [S2] —— 核心原文

> "The calibration cache data is **portable across different devices** as long as the calibration happens **before layer fusion**. Specifically, the calibration cache is portable when using the **IInt8EntropyCalibrator2** or **IInt8MinMaxCalibrator** calibrators or when `QuantizationFlag::kCALIBRATE_BEFORE_FUSION` is set. **For example, this can simplify the workflow by building the calibration table on a machine with a discrete GPU and then reusing it on an embedded platform.** Fusions are not guaranteed the same across platforms or devices, so calibrating after layer fusion cannot result in a portable calibration cache. **The calibration cache is, in general, not portable across TensorRT releases.**"

三条硬结论:
1. **架构维度**:NVIDIA 官方明确支持"独显(如 T4)上建表 → 嵌入式(Orin)复用",前提是校准在 layer fusion 之前做——**EntropyV2(IInt8EntropyCalibrator2)和 MinMax 两个校准器默认就是校准先于融合**,所以 T4→Orin 在"算法机制上"是官方允许路线。机理也自洽:动态范围是 FP32/FP16 网络的激活统计量,与部署 GPU 架构无关(SM75 vs SM87 不改变 float 语义)。[S2]
2. **版本维度**:本机表头 `TRT-8502-...`(8.5.2)→ 本机 TRT 10.3.0.30,**跨大版本复用官方明说"not portable, in general"**。实际通常能解析,但无兼容性承诺。[S1+S2]
3. **数据维度**(官方文档外的风险,票 22 已点名):校准表质量取决于校准数据分布是否代表部署数据。模型 zoo 的表是 T4 + 发布方数据集(pseudo 数据)生成,与 eqm5 实车相机分布不同;且**不同校准数据分布本身就会产生不同表**("The exact data in the calibration cache is not guaranteed to be bitwise identical when generated using different devices, batch sizes, or calibration inputs")。[S2]

### 2.3 Autoware 内部口径:EntropyV2 对 YOLOX 本身就有问题 [S1]

与 §2.2 的"官方允许复用"正交:**Autoware 一手源码在 calibrator 头文件里直接写了告警**:
`src/universe/autoware_universe/perception/autoware_tensorrt_yolox/include/autoware/tensorrt_yolox/calibrator.hpp`

- `Int8LegacyCalibrator`:"@warning We are confirming bug on **Tegra like Xavier and Orin**. We recommend use MinMax calibrator"
- `Int8EntropyCalibrator`(= IInt8EntropyCalibrator2/EntropyV2):"@warning This calibrator causes **crucial accuracy drop for YOLOX**."
- `Int8MinMaxCalibrator`:"@warning We **strongly recommend MinMax calibrator for YOLOX**"

即:就算 T4 表成功复用到 Orin,若表是 **EntropyV2** 生成的(本机 4 份全是 EntropyV2),YOLOX 精度风险在校准算法这一层就已经存在,与"哪块 GPU 校准"无关。

### 2.4 eqm5 特殊性:clip_value=6.0 时 T4 表实际不起作用 [S1+S2]

本机 eqm5 两处 yolox 参数(yolox_s_plus_opt 与 TLR 整图检测器)都配了 **`clip_value: 6.0`**。源码路径:
- `tensorrt_yolox.cpp:70-80`:clip_value>0 时**清空校准图片列表**(不需要校准数据);
- `tensorrt_conv_calib.hpp:116-126`(TrtConvCalib::quantization):input `setDynamicRange(0, 255)`,**每个层输出 `setDynamicRange(0.0, clip_value)`** —— 全网显式动态范围;
- 官方文档:"**Setting the dynamic range manually overrides the dynamic range generated from INT8 calibration**." [S2]

结论:按 eqm5 现行参数把 precision 切 int8,实际走的是**"clip 6.0 手工范围量化"**(模型名里的 `opt` 就是为量化训练/裁剪过的变体),T4 EntropyV2 表即使存在也被显式范围覆盖。**"T4 表直切"这个问题对 eqm5 现行两个 yolox 配置而言是伪命题**;只有当 `clip_value<=0` 且给了 `calibration_image_list_path` 时,校准路径才会激活(read_cache=true 会顺手把同目录 .table 读进来)。

---

## 3. RQ3: Orin DLA 对 YOLOX 类模型的算子覆盖率、限制清单、FP16 收益

### 3.1 DLA 支持层与限制(官方清单) [S2]

TensorRT 10.x《Working with DLA》:
https://docs.nvidia.com/deeplearning/tensorrt/10.x.x/inference-library/work-with-dla.html

**通用限制**:
- 最大 batch 4096;非 batch 维最大 8192;
- **不支持动态维度**(profile 的 min/max/opt 必须相等)——Autoware yolox 是静态 batch,不受影响;
- 单核最多并发 16 个 DLA loadable;同 loadable 内各层 batch 必须一致;
- **DLA 只支持 FP16/INT8 网络**("DLA support is currently limited to networks running in FP16 and INT8 mode"),不支持 fp32、不支持 strongly-typed 网络(另一章:"Strongly typed networks are not supported with DLA")。

**层支持表(Table 13 摘录)**:

| 层 | 精度 | 关键限制 |
|---|---|---|
| Convolution / FC | FP16, INT8 | 仅 2D;kernel≤32;stride≤8;通道≤8192;CBUF bank 约束 |
| Activation | FP16, INT8 | 仅 ReLU/Sigmoid/TanH/ClippedReLU/LeakyReLU;**Sigmoid/TanH 的 INT8 靠自动升级 FP16 实现** |
| Concatenation | FP16, INT8 | **仅 channel 轴**;INT8 时各输入动态范围必须一致 |
| ElementWise | FP16, INT8 | Sum/Sub/Product/Max/Min/Div/Pow;广播仅限 NC11/N111 形状 |
| Resize | FP16, INT8 | 恰好 4 个 scale;nearest 整数 ≤32,双线性 ≤4;**INT8 双线性放大范围时会升级 FP16** |
| Pooling | FP16, INT8 | MAX/AVERAGE;window≤8,stride≤16 |
| Slice | FP16, INT8 | 仅 4D、CHW 轴、**仅静态 slice** |
| Shuffle | FP16, INT8 | 4D;batch 维不得参与 reshape/transpose |
| Softmax | FP16, INT8 | **仅 Orin 支持**(Xavier 不行);optimized 模式轴维 ≤1024 且有近似误差 |
| Reduce | FP16, INT8 | 仅 4D、仅 MAX |
| Scale | FP16, INT8 | 仅 Uniform/Per-Channel/ElementWise,只有 scale+shift |
| Comparison / Unary | INT8 限定 | 输出必须立即接 Cast 等 |

**DLA 明确不支持的常用算子**(= 必然回落 GPU):Gather、TopK、NonMaxSuppression、NonZero、各类 plugin(含 **EfficientNMS_TRT**)、MatMul(非 FC 形态)、动态 shape 操作、GELU/SiLU 复合算子(需拆成 Sigmoid×Mul,Sigmoid 在 INT8 下还会被升 FP16)。[S2,按支持表反推]

### 3.2 YOLOX 类模型的 DLA 覆盖推断 [S5,依据 §3.1 支持表]

YOLOX-s(带 EfficientNMS_TRT 变体,Autoware 用形态)逐段:
- backbone/neck 卷积、SiLU(Sigmoid×Mul)、channel- concat、nearest Upsample(Resize)、Focus 切分(Slice)→ **理论可落 DLA**(但 SiLU 的 Sigmoid INT8 会升 FP16,混合精度段会打断融合);
- **头后处理:EfficientNMS_TRT plugin / plain 模型的 gather+topk 解码 → 必然回落 GPU**;
- 引擎会被切成 GPU↔DLA 多段,段间数据搬运成本高。

**实测印证** [S4]:论坛帖 268507(AGX Orin):YOLOX-x GPU INT8 **4.8ms** → `--useDLACore=0 --allowGPUFallback --int8 --fp16` 后 **23.9ms**(约 5× 恶化)。官方员工(AastaLLL)答复三点:
1. AGX Orin 64GB:GPU 2048 CUDA/64 Tensor core,INT8 sparse 最高 **170 TOPS**;**DLA 合计 105 INT8 sparse TOPS**;
2. "**DLA is used to leverage the GPU tasks. In general, it increases throughput instead of latency.**"(DLA 是吞吐/功耗器件,一般**不降单次延迟**);
3. "**The data transfer between GPU and DLA can lower the performance.**"(fallback 穿插时 GPU↔DLA 搬运拖累性能)。
https://forums.developer.nvidia.com/t/268507

另有一个 YOLOX+DLA **正确性**失败案例:Xavier 上 YOLOX(relu 版)GPU FP16 正常、DLA 结果错误,升级 JetPack 后 DLA 引擎构建直接报 `NVMEDIA_DLA ... Failed to bind input tensor`。[S4]
https://forums.developer.nvidia.com/t/213561

### 3.3 DLA-FP16 的实测收益口径 [S2+S3]

- 官方文档(Orin 专节):"Due to the difference in hardware specifications between NVIDIA Orin and Xavier DLA, **FP16 convolution operations on NVIDIA Orin can experience an increase in latency of up to 2x**."(Orin DLA 的 FP16 卷积相对 Xavier DLA 延迟最高翻倍)。
- 官方 jetson_dla_tutorial(Orin DLA 教程):trtexec 参数说明直书 "**--int8 ... This is required for best performance on Orin DLA**"。[S3] https://github.com/NVIDIA-AI-IOT/jetson_dla_tutorial
- DLA 的官方卖点始终是"offload + power-efficient + 独立流水线",不是延迟:"DLA is useful for offloading CNN processing from the GPU and is significantly more power-efficient";教程定性:"the DLA throughput is typically lower than that of the GPU"。[S2]
- **结论:Orin DLA-FP16 对延迟基本是负收益;DLA-INT8 才有可用吞吐,且价值在"腾 GPU"(票 08/17 的 GR3D 99% 场景)或功耗,不在单模型时延。**[S2+S4]

### 3.4 Autoware 侧 DLA 接线现状 [S1]

- `tensorrt_common`(autoware_cuda 树)`tensorrt_common.cpp:717-727`:`dla_core_id != -1` 时 `setDefaultDeviceType(kDLA)+setDLACore()+kPREFER_PRECISION_CONSTRAINTS+kGPU_FALLBACK`——标准 TRT DLA 三件套,fallback 全开。
- `tensorrt_yolox_node.cpp:42` 有现成 `dla_core_id` 参数(param.yaml 默认 -1);**DLA 打开无需改码,只改参数**。
- **`traffic_light_fine_detector` / `tensorrt_classifier` 的节点代码构造 `TrtCommonConfig(model_path, precision)` 时没传 dla_core_id**(默认 -1)——这两个包上 DLA 需要一行传参改动。
- `lidar_centerpoint` 的 `centerpoint_trt.cpp` 走纯 `setup()`,无 calibrator,也无 DLA 特化。

---

## 4. RQ4: Autoware 社区对感知 INT8 的既有实践

### 4.1 tensorrt_yolox(最完整的 INT8 实践) [S1+S4]

- **PR #3430 "perf: yolox acceleration"(2023-05 已合并)是 INT8 的奠基 PR**,原文:
  > "Additional calibration algorithms for int8 quantization have been supported. **Especially in terms of YOLOX, we observed a significant accuracy drop if we used `EntropyV2` calibration algorithm for int8 quantization. Therefore, we've added support for a more suitable algorithm (i.e., `MinMax`).**"
  https://github.com/autowarefoundation/autoware_universe/pull/3430
- 现行实现(本地源码 [S1]):三校准器 Entropy(=V2)/MinMax/Legacy 可选;`quantize_first_layer` / `quantize_last_layer`(首末 conv 回退 FP16 的部分量化)、`clip_value`(全网手工动态范围)、`calibration_image_list_path` 四个旋钮;校准表命名 `<onnx>.<EntropyV2|Legacy|MinMax>-calibration.table`,存在即自动读。
- **模型 zoo 的官方推荐用法是"手工 clip 路径",不是校准路径** [S1]:README 对 `yolox-sPlus-opt-pseudoV2-T4-960x960-T4-seg16cls`(注意模型名含 **T4**,即 T4 上调优/校准的模型)原话:
  > "To get better results with this model, users are recommended to use some specific running arguments such as `precision:=int8`, `calibration_algorithm:=Entropy`, `clip_value:=6.0`."
  配合 §2.4 的代码路径,这就是"6.0 手工裁剪范围 + input[0,255]"的显式范围量化——**发布方的 INT8 精度结论建立在手工范围上**,且从未公布 mAP 数字。
- 包内默认参数盘点 [S1]:`yolox_s_plus_opt.param.yaml` = **int8 + Entropy + clip 6.0**(上游默认即 INT8);`yolox_tiny.param.yaml` = fp16 + MinMax;`yolox_traffic_light_detector.param.yaml`(上游包)= fp16 + Entropy + clip 6.0。
- 社区没有"在 Orin 上重校准 YOLOX 并公布精度对比"的公开案例(全 Autoware 仓 issue/PR 搜 int8/DLA/calibration,与 yolox 精度相关的只有 PR #3430 与 PR #4068)。[S4]

### 4.2 lidar_centerpoint(无 INT8 通道) [S1]

- 全包 grep 无任何 calibrator/calibration 代码;`node.cpp:52` 只读 `trt_precision` 字符串,**没有 setupWithCalibrator 路径**。
- 即:CenterPoint 切 `trt_precision: int8` 只会置 `kINT8` builder flag——无 calibrator、无显式范围,TensorRT 对无范围的层会继续用高精度 kernel(等效白切,且个别有范围的层可能被量化),**不是可用功能**。[S1+S2]
- 上游与社区全部实践停在 FP16(eqm5 `ml_package.param.yaml` v4.1 = fp16)。BEVFusion(TRT 版,PR #10024)有 INT8 相关讨论但属另一模型族,参考意义有限。

### 4.3 官方推荐精度口径总结 [S1+S4]

| 模型 | Autoware 上游默认/推荐 | 来源 |
|---|---|---|
| yolox_s_plus_opt(粗检/960×960) | **int8** + clip 6.0(手工范围) | 包默认 param + README |
| yolox_tiny | fp16 | 包默认 param |
| TLR 整图检测器(yolox_s 960×960) | fp16(上游包默认;eqm5 同) | 两级 param 一致 |
| TLR 精检/分类器 | fp16 | eqm5 perception config |
| lidar_centerpoint | **fp16(唯一支持的推荐值)** | ml_package.param.yaml;代码无 int8 路径 |

---

## 5. 票 22 决策建议

前置事实(证据链):①eqm5 三个视觉模型全部有现成 int8/参数入口,CenterPoint 无 int8 通道 [S1];②eqm5 现行 yolox 参数 clip_value=6.0,切 int8 走手工范围路径,T4 表不参与 [S1+S2];③EntropyV2 对 YOLOX 有 Autoware 实证的显著掉点,MinMax 才是推荐校准器,但 eqm5 用不到校准器 [S1];④DLA 对 YOLOX 延迟是 5× 级反向恶化,且 Orin DLA-FP16 本身就慢(官方 2× 慢于 Xavier DLA、教程明言 INT8 才有最佳 DLA 性能)[S2-S4];⑤CenterPoint FP16→INT8 的官方实测收益只有端到端 -10.8%,且稀疏卷积骨干占 56% 无法量化 [S3];⑥DLA 设备在位但入口参数仅 tensorrt_yolox 暴露 [S1]。

### 路线矩阵

| 模型 × 路线 | 建议 | 理由(对应证据) |
|---|---|---|
| **yolox 粗检**(fusion 链,yolox_s_plus_opt,当前未启用) | **INT8 直切(现行 param:int8+clip6.0)= 首选,零额外工作**;不依赖 T4 表;不建议 DLA | 上游默认参数就是为该模型调好的 int8+手工范围(§4.1);切 int8 只改 param,精度验证走融合链 A/B;DLA 延迟 5× 恶化(§3.2)且该链路本就 6Hz 级无延迟刚需(票 17 实测 rois0 6.05~6.39Hz) |
| 同上(若去掉 clip6.0 走校准) | 不建议现状下做 | 需自备本机校准图集 + 换 MinMax(EntropyV2 掉点实证 §2.3);收益仅在校准数据分布差异大的场景,当前 clip 路径已闭环 |
| **TLR 精检 + 分类**(当前 FP16,常驻 10Hz) | **保守:维持 FP16**;候选:INT8(clip6.0 手工范围,TLR 整图检测器同款路径)+ 台架 A/B;DLA 卸载列为"腾 GPU"备选(需 1 行代码传 dla_core_id,预期延迟变差) | 精检/分类器节点代码未暴露 dla_core_id(§3.4);TLR 是语义敏感项(红灯误检直接打规划),INT8 未经 TLR 场景验证;DLA-FP16 负收益(§3.3),DLA-INT8 才有意义但要走 INT8 验证 |
| **CenterPoint**(生产常驻,FP16) | **维持 FP16,不切 INT8、不卸 DLA** | 代码无 int8 通道,切了也是空 flag(§4.2);官方实测 INT8 仅省 4.3ms/40ms 且骨干不可量化(§1.2);点云量化敏感(票 22 背景);DLA 不支持稀疏卷积/scatter,整体回落无意义(§3.1) |
| **DLA 整体** | **本轮否决,不投入**;若未来 GPU 仍 99%(票 08/17)再评估"TLR 整图检测器单模型 DLA-INT8 腾 GPU"实验 | DLA 价值=吞吐/功耗/腾 GPU,非延迟(§3.2 官方答复);YOLOX 类模型 DLA 实测反向恶化 + 正确性失败案例(§3.2/§3.3);要收益必须 INT8→精度风险重新进验证闭环,违背"一次出车只验一个变更" |

### 执行建议(与票 22 决议衔接)

1. **先台架后出车**:yolox 粗检 INT8 与融合链一起验(反正 fusion 默认关,开链即验),用 `bench_fullstack_053` + 回放 bag 对比 FP16/INT8 两个引擎的 processing_time 与检出数差异;量化产物自动落 `<onnx>.engine`,无精度对比工具链前不做出车决策。
2. TLR INT8 候选项排 fusion 之后:先 trtexec 单引擎 A/B(yolox_s_car_ped_tl_detector FP16 vs int8+clip6.0)看时延差值,差值 <2ms 就不值得进验证闭环。
3. 本机已有的 4 份 T4 EntropyV2 表**无需清理**(clip6.0 路径不读它生效);若未来做真校准,务必删旧表防止 read_cache=true 误用(表在 onnx 同目录自动加载),并换 MinMax + 本机图集。
4. 所有结论在车机实测复核前按 [S5] 处理;第 1、2 项的 trtexec 数字回来后更新本节。

### 主要来源清单

- 本地源码(一手):
  - `/home/nvidia/autoware/src/universe/autoware_universe/perception/autoware_tensorrt_yolox/include/autoware/tensorrt_yolox/calibrator.hpp`(三校准器 warning)
  - `.../autoware_tensorrt_yolox/src/tensorrt_yolox.cpp`(int8 分支、表命名、clip 清空校准图)
  - `/home/nvidia/autoware/src/core/cuda/autoware_cuda/autoware_tensorrt_common/include/autoware/tensorrt_common/tensorrt_conv_calib.hpp`(显式范围/部分量化)
  - `/home/nvidia/autoware/src/core/cuda/autoware_cuda/autoware_tensorrt_common/src/tensorrt_common.cpp`(DLA 接线)
  - `.../autoware_lidar_centerpoint/lib/centerpoint_trt.cpp`、`.../src/node.cpp`(无 int8 通道)
  - eqm5 树:`.../autoware_perception_config/config/traffic_light_recognition/**`、`autoware_eqm5.launch.xml`(fp16/fusion off)
- 本机文件:`/home/nvidia/autoware_data/tensorrt_yolox/*.EntropyV2-calibration.table`(表头 TRT-8502)
- NVIDIA 官方文档(TRT 10.x):
  - INT8 校准与缓存可移植性:https://docs.nvidia.com/deeplearning/tensorrt/10.x.x/inference-library/work-quantized-types.html
  - DLA 章节:https://docs.nvidia.com/deeplearning/tensorrt/10.x.x/inference-library/work-with-dla.html
- NVIDIA 官方 benchmark:
  - CUDA-CenterPoint Orin 实测表:https://github.com/NVIDIA-AI-IOT/Lidar_AI_Solution/blob/master/CUDA-CenterPoint/README.md
  - Orin DLA 教程(INT8 必要性):https://github.com/NVIDIA-AI-IOT/jetson_dla_tutorial
- Autoware 社区:
  - PR #3430(EntropyV2 对 YOLOX 掉点、引入 MinMax):https://github.com/autowarefoundation/autoware_universe/pull/3430
  - PR #4068(yolox_s_plus_opt 模型引入):https://github.com/autowarefoundation/autoware_universe/pull/4068
- NVIDIA 论坛(官方员工参与):
  - YOLOX-x Orin GPU vs DLA 实测与 DLA 定位答复:https://forums.developer.nvidia.com/t/268507
  - YOLOX+DLA 正确性/构建失败案例:https://forums.developer.nvidia.com/t/213561
  - YOLOX 无官方 benchmark 的口径:https://forums.developer.nvidia.com/t/329875
