# 票 27: JPEG 链送编解耦出采集回调线程（消除 VI overrun 停帧前科的架构同源风险）

- created: 2026-11-12
- status: ready-for-agent
- labels: ready-for-agent
- 来源: 相机驱动性能盘点（2026-11-12，拉取车端 1064e9b..cb8cba2 后重新定榜）

**What to build:** JPEG 发布链在编码器抖动时不再反压采集。采集回调只做
限流+入池（小帧池 2-3 槽），YUY2→I420 转换与 JPEGENC_InputData 送编移到
独立编码线程；池满丢本帧（与 raw 链帧池同款语义，保时序、延迟不发散）。

**背景：**
- 现状：转换+送编全程持锁同步跑在采集回调线程（mgr_camear_jpegenc 的
  Save），而 V4L2 仅 2 块 DMA 缓冲（V4L2_BUFFER_LENGHT=2，厂商冻结）且
  QBUF 立即归还——编码器一抖直接反压 VI。
- 前科：eqm5_cam_v4l2 实测记录（camera_drive_ros2_修改说明.md §6.2）——
  采集线程内 memcpy+发布致 tegra VI overrun **静默停帧，7 路停 5 路**。
  JPEG 链体积小不易触发，但架构同源；raw 长稳停帧观察未闭环（随迁包
  README 验收清单）。
- 2026-11-11 RT 根治（cb8cba2）后全开形态 7 路满帧 9.7-9.9Hz——本票不是
  当前瓶颈，是唯一"性能+可靠性"双收的驱动内部加固。

**设计约束：**
- 帧池结构复用 mgr_camera_raw 的 qFree/qReady + cv + 池满丢帧惯例
- 时间戳 FIFO 对齐语义不变：入池帧带 timespec，编码回调仍按序弹出
  （现 m_qFrameTs 机制保留或并入槽位）
- 锁外转换（槽位独占后转换，同 mgr_camera_raw 惯例）
- 编码线程跟不上时的丢帧限频日志，不刷屏

**验收：**
- [ ] `bash src/eqm5_camera/selftest.sh` 全绿（纯逻辑守卫，无 ROS 依赖）
- [ ] jpeg 帧 md5 改造前后逐字节一致（同一输入序列对照）
- [ ] 车机 7 路 compressed 10Hz 回归（`ros2 topic hz`）
- [ ] 1h 长稳帧号连续无停帧（对照 §6.2 前科场景）
- [ ] 不触碰 mgr_camera_raw / 发布器层（agnocast 双路径触点不动）

**Blocked by:** None（可立即开工）

## Comments

**2026-11-12 立票：** 相机驱动性能盘点会话产出。关联票 28（raw 直转，同批
无依赖）与票 12（V4L2 化——若落地，本票改动随采集层替换一并退役，但短期
vendor 层内仍值得加固）。
