# 16: JPEG 链切 JPEGENC 内存回调（MODE_MEMORY）——wontfix 候选

**Status:** wontfix 候选（2026-11-08 立票收口 spec 审计；触发条件见下）

**背景**：JPEG 链的"文件名传戳"经 2026-11-08 核实**并无磁盘 IO**——ROS2 构建
下文件名只是 Save() 与编码回调之间的内存 FIFO 载体（时间戳借 `demo/pic/…`
字符串形状传递），已等价改造为直接存 `timespec` 的队列（`mgr_camear_jpegenc.h`）。
SDK 的 `JPEGENC_MODE_MEMORY + JPEGENC_SetDataCallBack`（jpeg_encode_api.h:34-40,92）
内存模式改造因此**只剩代码整洁收益**：消除文件名形状协议、去掉 sscanf 语义依赖。

**现机制已具备的性质**：FIFO 同序弹出、队列空即跳过（回调先于入队的防御）、
无磁盘写入、实车验证过——改造不解决任何实际问题。

**重开触发条件**（满足其一才值得做）：
1. 换 SDK 版本导致文件模式行为变化（如编码器开始真落盘）
2. JPEG 链因其它原因需要大改、顺手迁移（单独为它动手仍不值）
3. 上游 agnocast/GPU 化浪潮触碰 jpeg 链（复用同一次重编窗口）

**验收（若做）**：`ENABLE_AGNOCAST` 同款双路径思路不适用——本票是单链内部改造，
验收 = selftest 既有断言 + 车机 A/B：jpeg 帧内容 md5 改造前后逐字节一致、
hz 不变、回调-输入对应关系无错位（连续 1h 长稳帧号连续）。
