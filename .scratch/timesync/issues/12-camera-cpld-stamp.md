# 12: 相机 CPLD 触发时间戳（等厂家答复）

**What to build:** 确认并启用 TZTEK SDK 预留的 CPLD 触发时间戳通路，把 7 路 GMSL 相机图像戳从"SDK 软件打戳"升级为"CPLD 上升沿锁存时间戳"（10ns 级，室外授时模式下时间源=GPS 卫星时间，§7.2）。已知事实（2026-11-05 Explore）：① 当前图像戳是 SDK 回调传入的 `struct timespec`（`camera_publish.cpp:190`，非主机 now()）；② demo 已含 `camera_drive/demo/inc/cpld_protocol_v1.h`（`TCpldV1TimeStampReq/Res` 时间戳查询/应答、`TCpldV1SetInitTimeReq`）但全源码零引用；③ 硬触发现状仅 `cfg/hb_j5dev.json` 的 `global.trig_fps`；④ `tztek-jetson-tool-internal-trigger-camera` 1.1 已装。问卷确认：接口启用方式（SDK 侧还是 demo 侧对接）、触发参数配置（间隔/脉宽/相位，cpld-test 工具）、外触发通道引脚（G1/H1/J1/K1/A3/B3）与本机 7 路接线的对应关系。可行则改 `camera_drive/demo`（重编仅 aarch64，见 AGENTS.md），不可行则维持现状（SDK 戳 + `CAMERA_STAMP_OFFSET_NS`）并关闭本票。

**Blocked by:** TZTEK 渠道（A4：SDK CPLD 时间戳接口启用方式）

**Status:** needs-info

- [ ] TZTEK 渠道打通（采购渠道 / 飞书链接申请访问 / deb 服务器凭据 221.224.80.18 三选一）
- [ ] 拿到 A4 答复：`cpld_protocol_v1.h` 接口启用方式（SDK 内部消费 / demo 对接）
- [ ] 可行性结论（启用 / 维持现状关闭票）
- [ ] （若启用）demo 对接 cpld_protocol_v1.h，图像戳换触发时间戳
- [ ] aarch64 重编 + 上车验证（`calib_camera_latency.py` 复测 δ，票 03 基线对比）
- [ ] 文档回填 `camera_drive_ros2_修改说明.md`

## Comments

**2026-11-05 grilling 定案：** 分支只立"等厂家答复"票。注意与票 03（相机延迟标定）口径衔接：若换触发时间戳，CAMERA_STAMP_OFFSET_NS 补偿的参考前提改变，须重标定。

**2026-11-06 降级为可选升级（TZTEK 渠道缺失裁决）：** 团队无 TZTEK 直接联系方式（手册无联系方式页，deb 服务器 401 需凭据）。重新盘点 A 组问卷后确认**本票是唯一被渠道卡死的项**——其余 A1/A2/A3/A5/A6/A7 均有替代路径（公开序列替代/实验验证/已自答/非阻塞），票 09/10/11 不受影响。降级理由：现状（SDK 软件打戳 + 主机钟已进 GPS 时基 + 票 03 标定工具）已满足 10ms 级对齐目标，触发时间戳（10ns 级）为精化项。**出路三选**：① 挂起等渠道（推荐，零成本）；② 找回渠道——采购渠道问供应商 / 飞书链接（tgzmh5kzed.feishu.cn/docx/HJRodIUpSoRhAKxcGWMcU68Yn7b 与 OoVwd3iBJostxgxsaUJcanZfnVN）申请访问 / 查交接材料拿 deb 服务器凭据；③ 自研备选——协议帧格式在 cpld_protocol_v1.h 内、ttyTHS1 串口协议已被 cpld-test 证明可用，可自实现时间戳查询客户端（中等工作量，不启动）。

**2026-11-05 手册精读补充（用户核查，A4 重大进展）：** ① 引脚↔外触发通道映射（p16-18）：G1=C4、H1=C5、J1=C8、K1=C7、A3=C6、B3=C5（**H1/B3 均标 C5，疑手册笔误**，问卷确认）；② 8 路 GMSL2 = v1~v8 = **video0~video7**（p42），本机 7 路相机的 video 节点映射问题解决；③ 硬触发配置语法已知（p46）：`sudo tztek-jetson-tool-cpld-test -d /dev/ttyTHS1 -t4 -c8 -f30 -w1000 -o 0`（类型/通道/频率 Hz/脉宽 μs/相位偏移）；④ 触发时间戳交互逻辑确认（p53-55）：trig1 基准 + CPU 在一个触发周期内读回，其余路时间戳由上层加偏移量。**遗留唯一未知**：SDK 侧 `TCpldV1TimeStampReq/Res` 的启用方式（SDK 内部消费还是 demo 对接）+ 固件 1.3 与工具兼容性（问卷 A4/A5 收窄后重发）。

**2026-11-06 重大路径发现（森云官方驱动侦察 → V4L2 化新解）：** 用户提供传感器清单：相机为森云 SG2-OX03CC-5200 GMSL2 系列（OX03CC，OmniVision 公开车规型号；760 前=H30X/前右后=G2F-H120UA/环视×4=H190X）+ 森云官方开源驱动仓库 github.com/SENSING-Technology/nvidia-jetson-camera-drivers。侦察结论：
1. **推翻前判**——此前推断"传感器 TZTEK 私有（lsmod 见 nv_imx185）"不成立：相机是森云公开型号，官方驱动存在（imx185 是 TZTEK 驱动复用的子设备注册名）；
2. **但森云全栈换驱动仍不推荐**：其载板支持列表只含官方 DevKit + 森云转接板，TZTEK 板需 DT 适配 + TZTEK 定制内核编译雷区（AGENTS.md）+ 7 路生产链路重验证；
3. **真正的解在脚下**：车机 `/dev/video0~7` 为 NVIDIA 标准 `tegra-video`（VI/RCE）框架设备，V4L2 buffer timestamp = **VI 硬件捕获时刻（TSC）**，锚主机钟、硬件级精度——**采集层 V4L2 化**（ros2_demo 弃用 libgeaccam，改标准 V4L2 读帧 + buffer timestamp）即可获得高质量采集时刻戳，**不再依赖 TZTEK CPLD 协议文档（A4 缺口消失，渠道问题不再卡相机）**；
4. DT 有 `tztek,camera_trigger`（trigger_gpio）——CPLD 触发相位与 V4L2 时间戳可并存；
5. 待验证（需先激活相机链路）：`sudo systemctl start jetson-cam-cfg`（或 tztek_camera.sh）后 `v4l2-ctl -d /dev/video0 --stream-mmap --stream-count=5 --verbose` 读 buffer timestamp 质量与帧间隔（2026-11-06 首次尝试超时，因链路未激活；ACL 已确认 nvidia 可读写）。
**路径重排**：a) 维持现状（够用）→ b) **V4L2 化（新推荐，中等工作量，解 A4）** → c) 自研 CPLD 客户端 → d) 森云全栈移植（不推荐）。本票性质随之从"等厂家"变为"工程决策 + 实现"。

**2026-11-06 补记：** 当场无相机物理连接，V4L2 时间戳实测顺延至相机就位。已确认不依赖相机在线的框架事实：tegra-video 标准 V4L2 框架、/dev/video0~7、nvidia 用户 ACL 读写、DT tztek,camera_trigger。**相机就位后的验证包（照跑）**：
```bash
sudo systemctl start jetson-cam-cfg && sleep 5        # 激活 GMSL 链路（或 tztek_camera.sh）
v4l2-ctl -d /dev/video0 --all                          # 确认格式/驱动信息
v4l2-ctl -d /dev/video0 --stream-mmap --stream-count=5 --verbose
```
判读：① 连续帧 timestamp 间隔稳定（触发模式下 ~33ms 对应 30Hz）；② 时间戳单调递增、数值为 monotonic 量级（TSC 硬件戳特征）；③ 多帧无跳变回退。三项达标 → 本票按"V4L2 化路径"立项（ros2_demo 采集层替换），A4 缺口作废。

**2026-11-06 修正（用户质疑成立）：** "TZTEK 板不在森云载板支持列表"≠硬件不兼容——支持列表的真实含义是**现成 DT overlay 的覆盖范围**（逐载板 i2c/GPIO/供电布线）。GMSL 驱动组件拆解：sensor（OX03CC）与 deserializer（max9296）驱动为芯片级、与载板无关；tegra-video 框架为 NVIDIA 标准（TZTEK 板实测就是它）。故**森云驱动移植到 TZTEK 板是中等偏大但可行的工程**：sensor/deser 源码可在 TZTEK Orin 内核编译（JP6/R36 标准 API，symvers+syncconfig 已知流程），DT overlay 按"森云模板 + 反编译 TZTEK DTB 实际布线（8 路节点/camera_X_Y-power/camera_trigger 均在现行 DTB 内）"重写。决策树修正：V4L2 化仍为首选（90% 收益零内核风险）；**仅当 V4L2 buffer timestamp 实测不达标、需内核级触发锁存时，森云驱动移植升级为可行第二方案**（不再是"不推荐"）。

**2026-11-12 增补（相机驱动性能盘点会话，拉取车端 1064e9b..cb8cba2 后）：**
- **RT 根治实车数据强化 V4L2 化的"去 SDK"收益项**：libgeccam 内部 20+ 线程写死 SCHED_RR 90 饿死整机（rear 雷达 4.2Hz/concat 1.4Hz/负载 62 而 idle 21%），已在 cb8cba2 以"源码线程去 RT（EQM5_CAMERA_RT_PRIO 可恢复）+ rt_demote_watchdog.sh 每 2s 运行时降级 SDK 线程"**绕行**根治——但 watchdog 是持续轮询的攻防态，V4L2 化（弃 libgeaccam）才是结构终解：SDK 20+ 线程、RT 护航队、V4L2 采集模型限制（2 缓冲 + QBUF 立即归还的厂商 demo 所有权模型，重构即票 17 语境的"动采集层"）三个问题一次消失。注意：缓冲数常量本身在仓内 v4l2cam.cpp 可改（cb8cba2 就改过该文件），"冻结"的是采集模型而非文件
- 时间戳收益口径不变：V4L2 buffer timestamp = VI 硬件捕获时刻（TSC 锚主机钟），落地方案可直接替代 CPLD 通路（A4 缺口维持作废）
- 验证包与决策树维持 2026-11-06 补记口径，相机就位即跑（半小时出结论）
- 关联票：perf-headroom 票 27（JPEG 送编解耦）是 vendor 层内短期加固，V4L2 化落地后随采集层替换一并退役；票 28（raw 直转）已因 vendored libyuv 无 YUY2→24bit 接口判死（wontfix 候选，票面有核验记录）
