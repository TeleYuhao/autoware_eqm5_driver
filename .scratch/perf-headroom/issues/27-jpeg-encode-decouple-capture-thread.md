# 票 27: JPEG 链送编解耦出采集回调线程（消除 VI overrun 停帧前科的架构同源风险）

- created: 2026-11-12
- revised: 2026-11-12（spec 审计：设计选型修正 + 边界钉死，见 Comments 修订记录）
- status: ready-for-agent
- labels: ready-for-agent
- 来源: 相机驱动性能盘点（2026-11-12，拉取车端 1064e9b..cb8cba2 后重新定榜）

**What to build:** JPEG 发布链在编码器抖动时不再反压采集——`JPEGENC_InputData`
送编从采集回调线程移到独立编码线程；采集回调只做限流 + YUY2→I420 转换入池
（有界）。池满丢本帧（与 raw 链帧池同款语义，保时序、延迟不发散）。

**背景：**
- 现状：转换+送编全程持锁同步跑在采集回调线程（mgr_camear_jpegenc 的
  Save），而 V4L2 仅 2 块 DMA 缓冲（V4L2_BUFFER_LENGHT=2）且 QBUF 立即
  归还——**InputData 在编码器忙时可阻塞**，一拖长下一帧无人接手 → VI
  overrun → 静默停帧。
- 前科：eqm5_cam_v4l2 实测（camera_drive_ros2_修改说明.md §6.2）——采集
  线程内 memcpy+发布致 tegra VI overrun **静默停帧，7 路停 5 路**。JPEG 链
  体积小不易触发，但架构同源；raw 长稳停帧观察未闭环。
- 2026-11-11 RT 根治（cb8cba2）后全开形态 7 路满帧 9.7-9.9Hz——本票不是
  当前瓶颈，是唯一"性能+可靠性"双收的驱动内部加固。

**线程模型（改造后）：**
```
采集回调:   限流 → 取空闲槽 → YUY2→I420 入槽(有界 ~1-2ms) → 入就绪队列 → 返回
编码线程(新): 出队 → JPEGENC_InputData → ts 入 m_qFrameTs FIFO → 还槽
SDK 编码线程: JpegEncCallBack → 弹 FIFO → 发布（不动）
```

**设计约束：**
- **转换留在采集回调内**（raw 链同款）：YUY2ToI420 是有界纯计算、无编码器
  依赖；比"拷 YUY2 入槽再转换"少一半内存流量（7.3 vs 15.6MB/帧），槽尺寸
  I420 3.1MB/路，且与 mgr_camera_raw 代码对称
- 帧池结构复用 raw 链惯例（qFree/qReady + cv + 池满丢帧）；槽 2~3 个
- 时间戳 FIFO 对齐语义不变：编码线程 InputData 后入队，SDK 回调同序弹出
- 锁外转换（槽位独占后，同 raw 链惯例）；SDK 调用只出现在编码线程
- **关停顺序**：Release 先 join 编码线程再 destroyHandle——编码中途销毁
  句柄是崩溃路径
- 新编码线程默认 SCHED_OTHER、不设 RT（与 cb8cba2 RT 治理口径一致）
- 池满丢帧限频日志，不刷屏

**改动面与边界：**
- 改动收敛于 `src/eqm5_camera/src/mgr_camera_jpegenc.{h,cpp}` 两个文件
  （selftest 加纯逻辑断言可选）；**camera_drive 零触碰**
- 重编 = 容器内 `colcon build --packages-select eqm5_camera`（aarch64，必带
  `-DCMAKE_BUILD_TYPE=Release`）；AGENTS.md 台架节"cd camera_drive/demo &&
  ./build.sh 4"是废弃 ros2_demo 的历史路径，**勿走**
- 内存代价：7 路 × 2~3 槽 × 3.1MB ≈ +44~65MB RSS（预算基线 RAM 非瓶颈）

**验收：**
- [ ] `bash src/eqm5_camera/selftest.sh` 全绿
- [ ] jpeg 帧 md5 改造前后逐字节一致（同一输入序列对照）
- [ ] 车机 7 路 compressed 10Hz 回归（`ros2 topic hz`，预期 9.7-9.9Hz 持平）
- [ ] 1h 长稳帧号连续无停帧（对照 §6.2 前科场景）
- [ ] 节点 Ctrl-C 干净退出（关停顺序验证，无崩溃无挂起）
- [ ] 不触碰 mgr_camera_raw / 发布器层 / agnocast 触点 / 编码器参数
      （mode 2、gpuid 0、质量 75）

**Blocked by:** None（可立即开工）

## Comments

**2026-11-12 立票：** 相机驱动性能盘点会话产出。关联票 12（V4L2 化——若
落地，本票改动随采集层替换一并退役，但短期 vendor 层内仍值得加固）。

**2026-11-12 同日修订（spec 审计，未开工前修正）：**
1. **设计选型修正**：原稿"转换与送编都移到编码线程"会使池装裸 YUY2、采集
   线程做整帧 memcpy——比"转换留采集线程、池装 I420"多一倍内存流量且槽
   更大（4.1 vs 3.1MB），换来的"采集线程更轻"是伪收益（YUY2ToI420 本就有
   界）。修正为只移 InputData，转换与 raw 链完全同款
2. **补实现坑位**：关停顺序（join 先于 destroyHandle）、新线程 SCHED_OTHER
   口径——原稿未记
3. **边界钉死**：改动面 2 文件 + camera_drive 零触碰 + 重编路径澄清（AGENTS.md
   旧 build.sh 条款是废弃路径）——源于"只用改 ROS 驱动"论证的耦合面核验
   （包内对 camera_drive 引用全部是注释/防污染守卫，零构建零运行时依赖）
