# 车端感知驱动单容器收口与 Orin 硬件加速优化

Status: ready-for-human（Tickets 01–06 已合入，Ticket 07 已完成 Orin 容器 Release 编译与自检，实车上电 A/B 验收待人执行）

> 配套词汇表见根目录 `GLOSSARY.md`；架构边界与被拒绝的替代方案见 `ADR-0003`（及既有 `ADR-0001`、`ADR-0002`）。

## Problem Statement

EQM5 车端感知驱动链路当前存在四类不必要的 CPU、上下文与内存带宽消耗，同时阻断了零拷贝/硬件加速路径的完整兑现：

1. **四路万集雷达多进程与高频冗余开销**：四台雷达当前以四个独立操作系统进程运行，多出三套 DDS 参与者与上下文调度开销；`UdpSocket` 轮询间隔固定在 `10 ms` 且在无包间隙频繁超时空醒；包接收与解码热路径在关闭调试发布的情况下仍每包无条件执行高精度计时与多次系统时钟读取（包含 `optional` 回退参数的及早求值与时间尺度合理性门的逐包读取）；默认配置仍将 `pointcloud_raw` 与 `packets` 挂在 ROS 图中且存在漏判进程内订阅者的门控缺口；`vanjee_points` 发布路径存在中间消息转码后再复制一遍的双重整云拷贝；四份实车配置仍把内核接收缓冲压在 `1 MB`，覆盖了代码层的 `8 MB` 防溢出默认值。
2. **相机驱动像素转换仍占用 CPU 且存在多余整帧拷贝**：虽然采集层已通过 DMA-BUF 承载图像且编码器已使用硬件 NVJPG，但 `raw 链` 仍由 CPU 执行两段 `libyuv` 全帧扫描转换，`compressed 链` 仍在采集回调中由 CPU 执行 `YUY2ToI420` 并因编码包装接口仅接收用户态指针而把整帧拷入内核缓冲；发布层先写入独立中间缓冲再 `resize + memcpy` 到消息载体，且 DDS 路径按值发布而非 `unique_ptr`。
3. **跨进程与双路径缺口**：相机节点当前只有独立可执行形态，尚不支持组件化加载进容器；同时在启用 Agnocast 传输分支时遗漏了 `camera_info` 发布，破坏了下游消费端的图像与内参对齐契约。
4. **文档与机理认知漂移**：部分配置、脚本及注释仍沿用“关闭 `libgeccam` 自建 RT 线程”等已证伪的归因表述，且外部感知解压容器在压缩直喂下承担约半核 CPU 解压开销。

## Solution

在**保持驱动仓内自闭优化、生产默认兼容调优 DDS 并补全 `ENABLE_AGNOCAST=1` 双路径能力**（不以改造外部 Autoware 栈为前提）的边界内，分两条主线落地优化：

1. **四路万集雷达单容器收敛与零冗余热路径**：
   - 将四路万集雷达默认整合入同一个独立的多线程组件容器，保持各雷达在线收包解码线程互不阻塞、同时支持离线回放四路并发解码，并保留最小依赖独立可执行节点作为兜底回退；
   - 默认仅保留下游实际消费的 `pointcloud_raw_ex`（`vanjee_points`）输出，在生产参数中关闭 `pointcloud_raw` 与 `packets` 广告，补全进程内订阅门控；同步把接收缓冲参数对齐至 `8 MB`、将 `polling_interval_ms` 参数化并保守调整至 `50 ms` 配合并行停机收敛关停耗时；
   - 消除调试计时、及早时钟求值、逐包时间尺度重复读表与 `vanjee_points` 双重整云拷贝。
2. **七路相机 Orin 硬件加速、消拷贝与组件化**：
   - 保持 `相机掩码` `223`、自由运行触发模式、`FrameGate` 限流、`raw 链 / compressed 链` 互斥边界以及 `RT 兜底守卫（rt_watchdog）` 默认开启（修正其机理说明为防范调度继承残余）；将节点补齐组件注册能力（仍与点云预处理容器进程隔离）；
   - 通过采集层回调透传硬件 DMA-BUF 描述符，在 `FrameGate` 放行后于采集线程同步通过 Orin 独立 2D 引擎 VIC 完成格式转换并入预分配硬件缓冲池、立即归还 V4L2 双缓冲，保持异步工作线程解耦不反压；`raw 链` 优先 VIC 直转 24-bit RGB，不支持时自动降级 VIC 转 BGRA 加四到三字节纯剥离（守住 `rgb8` 契约）；`compressed 链` 绕过闭源 CPU 指针包装，经 VIC 转入 YUV420 硬件缓冲池后由编码线程直调 JetPack Multimedia API 硬件 NVJPG 完成 DMA-BUF 零拷贝编码（无 Multimedia API 头文件环境自动回退现路径）；
   - 将图像与点云发布抽象统一收口为直接向最终输出消息（`unique_ptr` 或 Agnocast 借用消息）填充数据，消除中间缓冲拷贝，并补全 Agnocast 分支下的 `camera_info` 1:1 同戳 DDS 发布。

## User Stories

1. As a 系统集成工程师, I want 四路万集雷达默认运行在同一个独立多线程组件容器内, so that 减少三个独立进程与三套 DDS 上下文开销，同时保持在线收包互不阻塞与离线回放并发解码。
2. As a 驱动维护者, I want 在无额外依赖的受限环境中仍保留最小依赖版万集驱动可执行入口, so that 单容器主形态不可用时仍有零第三方依赖的保底启动方案。
3. As a 感知下游用户, I want 四台雷达默认仅对外发布实际被消费的 `pointcloud_raw_ex` 点云话题, so that ROS 图中无冗余大流量点云/原始包广告，避免误订阅或全量录包引入意外重组与拷贝。
4. As a 标定与调试工程师, I want `pointcloud_raw` 与 `packets` 保留参数化发布开关并同时受跨进程与容器内订阅门控约束, so that 需要做厂家格式对比或离线包回放时可改配重开，且容器内订阅者存在时不会被误判为零订阅。
5. As a 实车测试工程师, I want 四份生产雷达参数均采用 `8 MB` UDP 接收缓冲与可配置的轮询间隔（默认 `50 ms`）且四路可并行停机, so that 帧簇突发不溢出丢包、空闲轮询减少且单容器 Ctrl-C 停机保持迅速。
6. As a 性能调优工程师, I want 关闭调试话题时不执行逐包 `steady_clock` 计时、收包时间戳不因 `optional` 回退而重复读取系统时钟且时间尺度合理性门不再逐包读钟, so that 消除高包率下每秒数万次无意义的时钟系统调用。
7. As a 感知下游用户, I want 感知实时直喂场景采用 `raw 链`（`rgb8`）结合 Orin VIC 硬件转换直出未压缩图像, so that 既省去 CPU 色彩空间遍历，又彻底消除压缩编码与下游约半核 CPU 的软件解压开销。
8. As a 相机驱动维护者, I want `raw 链` 在 Orin 硬件不支持 VIC 直出 24-bit RGB 时自动降级为 VIC 输出 BGRA 加纯字节对齐, so that 无需人工切换或改动消费端 `rgb8` 契约即可稳定出图且不占 GPU 推理算力。
9. As a 数据采集工程师, I want `compressed 链` 在有 Multimedia API 环境的 Orin 上直接通过 VIC 与硬件 NVJPG 完成 DMA-BUF 零拷贝编码, so that 消除采集线程里的 CPU YUY2 转 I420 计算与编码前整帧内存拷贝。
10. As a 开发机协作者, I want 在缺失 Multimedia API 头文件的 `x86_64` 环境中相机包纯逻辑与语法守卫仍可正常通过并回退编译旧编码路径, so that 本地开发与 CI 门禁不被车机专用头文件阻塞。
11. As a 驱动性能工程师, I want 相机与雷达发布接口直接向最终输出消息填充数据并用移动语义发布, so that 消除多余的中间图像缓冲与点云双重整云拷贝，同时兼容 DDS 零拷贝指针传递与 Agnocast 共享内存借用缓冲。
12. As a 融合与感知算法用户, I want 启用 `ENABLE_AGNOCAST=1` 时相机依然以 1:1 图像同戳频率通过 DDS 发布 `camera_info`, so that 下游基于 `message_filters` 的时间同步对齐在切换传输层后依然正常匹配。
13. As a 实车运行安全保障者, I want 相机节点保持与 `pointcloud_container` 进程隔离、V4L2 双缓冲仅在硬件转换完成入池期间短时持有并立即归还、同时保留 `RT 兜底守卫（rt_watchdog）`, so that 不会发生 V4L2 反压停帧、容器故障连坐或异常进程实时调度饿死其他传感器的现象。
14. As a 系统架构与运维人员, I want 相机节点同时支持组件化注册与独立启动入口，且文档注释准确反映各硬件单元、RT 兜底守卫与 `trigger_mode=0` 现状, so that 未来按需迁入 Agnocast 容器无障碍且新成员不被过时机制误导。

## Implementation Decisions

- **万集单容器编排与保底形态**：默认启动编排将四台雷达对应的 `VanjeeRosWrapper` 组件装入同一个独立的 `rclcpp_components` 多线程组件容器（各节点保持各自绝对命名空间与 `vanjee_points` 到 `pointcloud_raw_ex` 的重映射）；提供可切换参数支持在启用 Agnocast 时改用对应容器执行器，并保留最小依赖版独立节点作为显式启动兜底分支。严禁将该容器与下游含 `cuda_blackboard` 的点云预处理容器合并。
- **雷达输出控制、缓冲与轮询策略**：生产配置文件统一关闭 `pointcloud_raw` 与 `packets` 发布开关，接收缓冲统一设置为 `8000000` 字节，新增连接参数 `polling_interval_ms` 并置为 `50`。发布侧订阅门控在现有 `get_subscription_count()` 基础上补充 `get_intra_process_subscription_count()` 检查。容器/接口层在停止多路硬件接收时先并行触发停止状态再统一等待线程结束，使停机上限维持在单倍轮询周期量级而非四倍串行叠加。
- **雷达热路径时钟与拷贝消除**：
  - 将 UDP 接收与解码器的高精度计时测量置于调试/诊断开关门控之下，调试关闭时不触发逐包 `steady_clock` 调用；
  - 将收包回退系统时钟从 `optional::value_or` 改为按需分支求值，确保存在内核硬件/套接字时间戳时不产生多余 `system_clock` 调用；
  - `VANJEE_STAMP_SCALE_GATE_NS` 合理性门不再对每个 MSOP 包重复读取系统时钟，改为复用包接收时刻（或按 scan 周期抽样比对）；
  - 点云发布接口由“外部先转成完整消息再复制进最终载体”调整为“发布抽象先分配 DDS `unique_ptr` 或借用 Agnocast 消息，由调用方直接按目标字段布局写入 `data` 后移动发布”，彻底消去 `vanjee_points` 双重拷贝。
- **相机硬件加速与异步池隔离契约**：
  - 扩展 V4L2 采集封装层回调契约，向管理器传递当前采集槽的 DMA-BUF 文件描述符；启用硬件转换路径时跳过对采集缓冲的无用 CPU 映射与同步；
  - 采集回调线程执行顺序固定为：`FrameGate::allow()` 限流 → 从有界硬件缓冲池取空闲槽（池满丢弃当前帧保时序）→ 同步调用 `NvBufSurf::NvTransform`（计算后端指定为 `VIC`）完成硬件格式转换与离场复制 → 立即返还 V4L2 双缓冲队列 → 提交就绪槽唤醒异步发布/编码线程；
  - `raw 链` 在初始化时对 VIC 输出 `NVBUF_COLOR_FORMAT_RGB` 执行一次探测验证，成功则异步线程直接向目标发布消息拷贝/同步 `rgb8` 像素；若 VIC 驱动拒绝 24-bit `RGB`，自动切换为 VIC 输出 `NVBUF_COLOR_FORMAT_BGRA` 并在异步线程经 `libyuv::ARGBToRAW` 剥离 Alpha 通道维持 `rgb8`；若 VIC 整体不可用再降级回两段 `libyuv` CPU 转换；
  - `compressed 链` 在具备 JetPack Multimedia API 编译环境时启用全硬件编码路径：VIC 将采集帧转为 `NVBUF_COLOR_FORMAT_YUV420` 写入三槽硬件表面池，异步编码线程调用 `NvJPEGEncoder::encodeFromFd` 完成编码并将时间戳压入对齐队列，回调弹出时间戳发布；缺省头文件环境下通过条件编译保留原 `libyuv` + `libjpegenc` 路径确保兼容性；
  - 硬件参数（如 `mask:=223`、自由运行 `trigger_mode=0`、质量 `75` 等）与线程非实时默认策略（`SCHED_OTHER`）维持不变。
- **相机发布层接口与组件化**：
  - 统一 `IImagePub` 发布接口支持零中间缓冲写入（发布器借出/分配 `unique_ptr` 或 Agnocast loaned 消息缓冲给转换/编码产出方直接写入后发布），消去 `m_pRgb` 中间数组与栈消息复制；
  - 修正 Agnocast 发布适配器在构造时忽略节点引用的问题，确保 `ENABLE_AGNOCAST=1` 下同样通过 DDS 发布者以 1:1 图像同戳发送 `camera_info`；
  - 为 `TztekCameraNode` 补充 `rclcpp_components` 组件注册并保留独立可执行入口，维持独立进程运行，不与下游预处理容器混装；保持 `rt_watchdog` 默认开启并更正相关脚本与源码注释中关于 RT 继承的描述。

## Testing Decisions

- **测试准则**：所有自动化测试均通过公开组件边界、启动描述及外部话题/字节输出验证行为（逐点几何等价性、RGB 字节顺序、消息存在性、订阅门控开关、停机时长与时间尺度合理性告警），不针对私有成员函数或内部线程状态编造脆弱测试，不构造重算被测公式的同义反复断言。
- **Seam 1：万集雷达组件容器 + 参数/回放集成 Seam（辅以现有 `TestUdp` 生命周期边界）**
  - *测试范围*：复用并扩展既有 `TestUdp` gtest 覆盖 `polling_interval_ms` 轮询超时与 `unsubscribe()` 停机窗口上限；在 `nebula_vanjee` 现有 gtest 套件高层新建基于真实组件加载/参数配置与本地回环 UDP MSOP 夹具的集成测试，验证四份配置开关（`publish.*`、`8 MB`、`50 ms`）、跨进程与容器内 `订阅门控`、离线多路并发回放、消拷贝后 `PointCloud2` 内容逐点一致，以及多实例容器快速停机收敛。
  - *Prior art*：现有 `TestUdp` 环回测试套件、基于真实二进制包夹具的 `Vanjee750` / `Vanjee760` 解码数值对账测试套件。
- **Seam 2：相机 `selftest` 统一入口 + Orin 板载端到端实测 Seam**
  - *测试范围*：复用 `eqm5_camera` 现有的 `selftest` 多段验证架构（纯逻辑、条件语法检查、`launch` 描述结构断言、`aarch64` `libyuv` 色彩字节序探测），补充覆盖 `BGRA → rgb8`（`ARGBToRAW`）红蓝字节序守卫、组件化发布及 `Agnocast` 下 `camera_info` 行为的静态与逻辑断言；硬件直通（VIC 格式探测/降级、`NvJPEGEncoder::encodeFromFd`、消除 CPU 转换后的真实 `tegrastats` CPU 降幅）在 Orin `aarch64` 目标机通过 Release 编译与实机双链对比（逐像素色差检查、JPEG 一致性、60s+ 长稳与 `camera_06/07` 实流核验）完成最终闭环。
  - *Prior art*：现有 `eqm5_camera` 纯逻辑与集成接线自检脚本、像素字节序红蓝探测单测、以及车机端双链对照与 `tegrastats` 测量规范。

## Out of Scope

- 修改或重新编译外部仓库的 Autoware 感知/预处理包（如 `/home/autoware` 的 `autoware_agnocast_wrapper`）或强制全车默认切换 `ENABLE_AGNOCAST=1`；
- 将万集雷达或相机节点迁入 Autoware 的 `pointcloud_container`；
- 重新启用经基准测试证实 CPU 负收益的 Orin 硬件 JPEG 解码（`libnvjpeg` / `nvjpegdec`）；
- 引入基于 `NVENC`（`libvideoenc`）的 H.264/H.265 视频编码流或改造录包脚本消费格式；
- 修改 `CameraInfo` 发布频率、改用 `transient_local` 锁存语义，或重写相机底层 `libgeccam` 采集栈突破 V4L2 双缓冲硬件约束；
- 修改 `camera_drive/` 下的遗留厂家示例源码与库文件。

## Further Notes

- **跨平台构建边界**：`x86_64` 开发机缺失 `/usr/src/jetson_multimedia_api` 与 `aarch64` Tegra 多媒体库，相机全硬件编码路径及真实包编译须以 Orin 容器内的 `Release` 构建和板载试跑为最终裁决；本机通过条件编译保护与独立语法/纯逻辑自检保证开发机与 CI 门禁全绿。
- **车机验证进度（2026-12-10）**：已在车端 `192.168.31.203` `autoware-eqm5` 容器验证 `-DEQM5_AGNOCAST=ON`（17 包）与 `-DEQM5_AGNOCAST=OFF`（全仓 21 包）`Release` 编译、`colcon test`（`127/127`）及 `aarch64` `bash src/eqm5_camera/selftest.sh`（162/162 + `libyuv` `I420ToRAW`/`ARGBToRAW` 守卫 + 17/17）；`NvJPEGEncoder::encodeFromFd` 为同步接口（不经异步回调 FIFO，直接按槽透传时间戳；压缩前未知输出长度，故先编入复用 `m_pOutBuf` 再按实际长度直接分配/写入 `PublishDirect`）。实车上电后的 `tegrastats`、像素色差与 `camera_06/07` 实流尚待实机核验（见票 07）。
