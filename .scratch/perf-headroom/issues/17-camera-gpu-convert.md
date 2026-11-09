# 17: 相机 YUY2→RGB 的 GPU 转换（NPP/VIC + DMA-BUF）——blocked，搭 agnocast 浪潮的车

**Status:** blocked（blocked by：票 12 残留③全栈并发收口、票 14 复测闭环、
agnocast 车测 A/B 数据回收——见 `eqm5_camera/docs/容器化与agnocast车测指南.md`）

**提案**：发布线程内用 NPP `nppiYUV422ToRGB_8u_C2C3R` 单步完成 YUY2→RGB，
输入侧经 Tegra 统一内存/DMA-BUF 直读采集缓冲。

**评估结论（2026-11-08，含与用户对账）**：
- 方向成立（=方案 B 档），且 agnocast 打通后"驱动 GPU 转换 + 零拷贝传输 +
  感知直读"构成完整收益链——**在此之前收益被 DDS 边界截断，单做 ≈0.2 核**
- GR3D 容量无虞（票 12 实测 5.7%→17.6%），"GPU 忙"反对不成立
- 仍然成立的约束：① V4L2 仅 2 块 DMA 缓冲且 QBUF 立即归还，"零拷贝"名不副实
  （真零拷贝要动厂商冻结采集层）；② 票 14 教训=变换管线是静默缺陷高发层，
  修复绑 0.53、复测未闭环；③ 相机驱动 CUDA 化的失败模式=原始流静默挂
- 若做，**优先评估 VIC（NvBufSurfTransform）**：独立 2D 引擎，不与感知 CUDA
  链争抢 SM/GR3D；NPP 仅当 VIC 不支持 YUY2 打包 422 输入时备选

**触发条件（满足其一重开）**：
1. agnocast 端到端打通且实测 DDS 税消失后，转换仍占感知链时延的可观比例
2. 相机规格升级（4K / 30fps×多路）使转换 CPU >1 核
3. 票 12/14 收口后的 GPU 化浪潮统一重编窗口（边际成本最低的时机）

**验收（若做）**：复用票 12 双链对照方法论——CPU libyuv 链 vs GPU 链并行，
逐字节/色差对照（BT.601 系数与 libyuv 对齐验证，红/蓝探测帧扩展到 GPU 路径）、
status 检查、60s 长稳；transformed 输出空间签名非本地系。
