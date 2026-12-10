# 04: 相机节点组件化、RT 兜底守卫勘误、发布直填消拷贝及 Agnocast camera_info 补全

**What to build:** 为相机节点补齐 `rclcpp_components` 组件注册并保留独立可执行入口（维持与下游 `pointcloud_container` 进程隔离）；依据静态符号审计结果修正 `RT 兜底守卫（rt_watchdog）` 相关注释、启动说明与脚本中的真实机理描述（防范实时调度继承残余，而非 `libgeccam` 自建 RT 线程），同时保持默认开启；升级相机图像发布器抽象（覆盖 DDS 与 Agnocast 双路径），支持由发布器直接提供最终输出消息缓冲供工作线程直写（去除 `raw 链` 中的中间 RGB 缓冲与栈消息复制）；修复 `ENABLE_AGNOCAST=1` 分支构造发布器时丢弃节点引用的缺陷，补全该路径下 1:1 图像同戳的 DDS `camera_info` 发布；同步扩展 V4L2 采集回调契约透传 DMA-BUF 文件描述符，供后续硬件转换链路使用并保留现有指针回退语义。

**Blocked by:** None（can start immediately）

**Status:** done

- [x] `eqm5_camera` 节点支持以组件与独立可执行双形态编译注册，启动接线结构断言通过，且 `rt_watchdog` 口径与 `GLOSSARY.md` 一致
- [x] 发布层不再持有中间图像拷贝缓冲，DDS 路径按 `unique_ptr` 发布，启用 `EQM5_AGNOCAST=1` 时七路相机的 `camera_info` 与图像保持同戳 1:1 DDS 发布（语法与结构自检通过）
- [x] `bash src/eqm5_camera/selftest.sh` 在 `x86_64` 开发机全部通过（树清洁、口径 lint、纯逻辑 107/107、ROS 语法守卫含 `EQM5_AGNOCAST_ENABLED=1`、集成接线 17/17；注：`aarch64` Orin 全量 Release 编译与 `libyuv` 字节序守卫仅限车机执行，已顺延至票 07 闭环验收）
