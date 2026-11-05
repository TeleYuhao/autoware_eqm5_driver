# 08: 零拷贝落地路径——微基准已量化 DDS 税 33%/核，intra 优先、agnocast 对齐版本

**Status:** ready-for-agent（分两步：intra 车上复测 → agnocast 版本对齐）

## 微基准结果（2026-11-05 实测，容器内，工具 /tmp/zc_bench 不入仓）

| 场景 | CPU 占用 | 说明 |
|---|---|---|
| inter：双进程 DDS 全序列化 | **34.2%/核**（pub 15.7 + sub 18.5） | 发布+订阅两端都交税 |
| intra：单进程 use_intra_process_comms | **1.1%/核** | unique_ptr 直传，零序列化零拷贝 |

负载与实车等价：PointCloud2 64600 点×32B=2.07MB @40Hz ≈ **83MB/s**（4 路雷达
聚合）。回调含等量数据访问（非空转）。**DDS 税 ≈ 33%/核，零拷贝 31 倍差**。

实车放大：`raw_ex → crop_box×2 → ring_outlier → concat` 四跳全在
`use_intra_process=false` 下走 DDS 回环，粗算仅传感链内部搬运就吃 **~1 个
完整核**——与感知链饥饿（CUDA 票据未消费/掉率）定量吻合。

## 第一步（优先）：intra 车上复测

overlay 注释记录的 2026-10-22 bug：开启后 concat 5.7MB 大消息对
cuda_blackboard 的 compatible 订阅"回调仅一次后不再进入"，检测链全断——
这是**功能性阻塞**，不是性能问题，必须先复现/排除：

- [ ] 上车（或台架带雷达）把 overlay `pointcloud_preprocessor.launch.py`
      `use_intra_process` 置 true，跑 30 分钟看 concat→perception 链
      是否复现断流；不复现则直接保留开启，白赚 ~1 核
- [ ] 若复现：定位 rclcpp intra 大消息 bug（Humble 已有多个 intraprocess
      修复，查是否升级 rclcpp 可解），按上游 ticket 推进
- [ ] 收益确认：tegrastats 对照（票 01 数据）

## 第二步：agnocast（跨容器零拷贝，concat→perception 一跳）

**现状盘点（2026-11-05）：**
- 内核模块：✅ 已 DKMS 编译安装（宿主机 `agnocast-kmod-v2.3.3`，
  `/lib/modules/.../updates/dkms/agnocast.ko`），未加载
- 用户态：✅ **已对齐 2.3.3**（本轮完成）——`/home/autoware/src/middleware/
  external/agnocast` checkout `2.3.3` tag，8 包重编（agnocast/agnocastlib/
  agnocast_ioctl_wrapper/agnocast_components/cie×2/ros2agnocast/e2e）+
  autoware_agnocast_wrapper 重编，全绿；链接面扫描证实整个 Autoware 安装树
  只有 agnocast 自带样例链接 libagnocast，升级零爆炸半径
- agnocastd：**2.3.x 已移除**（无需守护进程，改用 agnocast_component_container_mt
  专用容器）——部署链比预期少一环

- [x] 版本对齐：容器内重编 agnocastlib 2.3.3 与内核模块同版（本轮完成）
- [ ] **宿主机（sudo，用户操作）**：`sudo modprobe agnocast`——**2026-11-05
      实测失败：Exec format error**。已排除（无 sudo 侧验尸）：ELF 架构正确
      （aarch64 relocatable）、vermagic 与运行内核逐字一致、DKMS 为升级后
      内核(36.4.7)配套头文件所编、内核/头文件时间线自洽。DKMS 日志有一条
      "compiler differs from the one used to build the kernel"（内核 gcc-12，
      DKMS gcc-11）。**内核确切拒绝理由在 dmesg**：复现失败后
      `sudo dmesg | tail -8` 抓取（预期候选：module_layout CRC 不一致 /
      签名强制 / BTF），拿到原因再定修复（首选 `sudo dkms remove agnocast/2.3.3
      --all && sudo dkms install agnocast/2.3.3` 全新重编重试）。**容器无需
      任何操作**：`autoware-eqm5` 是 `Privileged: true` 特权容器，/dev 与
      宿主机共享（实测 nvhost/nvmap 全可见），模块加载后设备节点自动进容器
- [ ] **容器内**：`ls /dev/agnocast` 确认可见，跑 `agnocast_e2e_test`
      （已是 2.3.3）验证内核态链路通
- [ ] 传感链切换 `agnocast_component_container_mt` + `ENABLE_AGNOCAST=1`，
      验证 concat→perception 跳零拷贝生效
- [ ] tegrastats 对照量化

## Blocked by: 上车/台架（第一步）；sudo（第二步模块加载）

## Comments

**2026-11-05 创建：** 微基准与现状盘点来自用户"零拷贝测试能不能先做"的
追问。结论：测试已做（上表），intra 是低垂果实（无新基础设施，风险=复现
10-22 的功能性 bug），agnocast 是完整方案（多一步版本对齐 + 模块加载）。
