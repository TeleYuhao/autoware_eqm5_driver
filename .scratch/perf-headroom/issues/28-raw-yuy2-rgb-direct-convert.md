# 票 28: raw 链 YUY2→RGB 一步直转——wontfix 候选（接口实证：前提不成立）

- created: 2026-11-12
- status: wontfix 候选（立票当日接口核验后收口，见 Comments）
- labels: wontfix
- 来源: 相机驱动性能盘点（2026-11-12，拉取车端 1064e9b..cb8cba2 后重新定榜）

**原提案：** raw 发布链的两段色彩转换（采集线程 YUY2ToI420 入池 → 发布线程
I420ToRAW）改为一步直转，省一次全帧扫描 ≈0.1-0.2 核。

**接口实证（2026-11-12，vendored libyuv 头文件核验）：**
- 仓内 SDK libyuv 的 YUY2 出发接口只有两个：`YUY2ToI420`（convert.h:205，
  现用）与 `YUY2ToARGB`（convert_argb.h:671）——**不存在 YUY2→24bit(RAW)
  直转接口**
- 唯一直转 `YUY2ToARGB` 输出 4 字节/像素，与发布口径 rgb8（3 字节/像素，
  "与现解压链喂给模型的编码一致，消费端零改动"不变量）不符；转换后重排
  到 3 字节 = 又一次全帧扫描，收益归零且中间缓冲 3.1MB→8.3MB 反涨
- 现两段链的较重一段（I420ToRAW）已在发布线程，采集线程仅承担
  YUY2ToI420（1080p NEON 约 1-2ms/帧），10Hz 周期 100ms 下无反压风险
  ——与票 27 限 jpeg 链的边界裁定一致

**重开触发条件（满足其一）：**
1. libyuv 升级提供 YUY2→24bit 等价直转接口（对齐时核 vendored 版本）
2. 消费端接受 rgba8/bgra8 编码（打破 rgb8 零改动不变量，需消费方主导）
3. 票 17（GPU 转换）落地——直接取代本方向

**Blocked by:** None

## Comments

**2026-11-12 立票即收口：** 相机驱动性能盘点会话产出。原按 ready-for-agent
立票，提交前正确性核验发现 vendored libyuv 接口面不含直转路径，前提不
成立，当日降级 wontfix 候选。核验记录：`grep YUY2To sdk/inc/libyuv/
convert*.h` 仅两接口（上述行号）。
