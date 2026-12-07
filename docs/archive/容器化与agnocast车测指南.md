# 相机容器化与 agnocast 车测指南

> 目标：把 `eqm5_camera` 纳入 Autoware 容器，验证 agnocast 零拷贝发布端到端，
> 拿到 DDS→agnocast 的 A/B 实测数据。前置：车端 autoware.universe 已升 **0.53**、
> agnocast 全量可用（票 08 死锁解除条件 + 票 14 TF 修复均已随 0.53 到位）。
> 分工：本文档 + 代码由开发机准备；车上执行与数据采集按卡操作。

## 0. 三步走总览与收益锚点

| 步骤 | 内容 | 收益锚点 |
|---|---|---|
| ① 相机进容器 | 设备透传 + env 对齐 | 消除跨容器 SHM 退化风险（UDP 回环税 33%/核，票 08 实测） |
| ② agnocast A/B | `EQM5_AGNOCAST=ON` 编译 + `ENABLE_AGNOCAST=1` 运行 | DDS 税 + 序列化/反序列化整段消失（190~430MB/s 搬运） |
| ③ GPU 转换（后续票） | NPP/VIC 替代 CPU libyuv | 仅 ~0.2 核；**必须排在 ② 之后**，否则收益被传输边界截断 |

## 1. 代码入口（本仓已备）

- `src/eqm5_camera/src/agnocast_transport.hpp`：传输工厂，DDS/agnocast 二选一；
  agnocast 触点全部隔离在此文件（核对清单见 §6）
- 编译开关：`-DEQM5_AGNOCAST=ON`（CMake option，env `EQM5_AGNOCAST=1` 可作缺省）
- 运行开关：`ENABLE_AGNOCAST=1`（逐节点，构造时读定）
- **门控 OFF（缺省）= 纯 DDS，行为与历史逐位一致**——x64 selftest 全绿即此路径

## 2. 前置状态核对（上车第一件事）

- [ ] `cat /etc/eql版本` / autoware 版本 = 0.53（`autoware.universe` 版本文件）
- [ ] `lsmod | grep agnocast` 内核模块已加载（票 08 基础设施：模块+用户态 2.3.3 对齐）
- [ ] `pgrep agnocastd` 守护进程在跑（或按 agnocast 部署方式确认自启）
- [ ] 宿主机 `setup_env.sh` 已跑过（重启后 udev/systemd 持续生效）
- 以上合并进了容器内自检脚本：`container/check_env.sh`（退出码即结果）

## 3. 第一步：相机进容器

1. 按容器现有方式拉起 Autoware 栈容器（privileged），增量透传见
   `docs/archive/device-passthrough.md`（--privileged 已具备则零增量）
2. 仓代码挂载/拷入容器后 `colcon build --symlink-install`（容器内整仓编译为既有惯例）
3. **SHM 域一致性**：容器内 `check_env.sh` 会查 `CYCLONEDDS_URI`——必须与
   Autoware 栈同源（AGENTS 已知坑：env hook 重写 URI，清空须在所有 source 之后）
4. 起相机（容器内）：
   ```bash
   ros2 launch eqm5_camera camera.launch.py          # 缺省 jpeg + DDS（与历史一致）
   ```
5. 通过判据：`ros2 topic hz /sensing/camera/camera_01/image/compressed` ≈ fps_cap；
   7 路话题齐；容器内无权限类报错

## 4. 第二步：DDS 基线实测（10 分钟，agnocast A/B 的对照组）

- [ ] `ros2 topic bw /sensing/camera/camera_01/image_raw`（format:=raw 起一路）
- [ ] `tegrastats --interval 1000` 采 60s：记录 CPU 占用（格式 raw：单路 ≈0.05~0.1 核）
- [ ] `ros2 topic hz` 抖动（max/min 间隔）
- [ ] iceoryx/SHM 生效确认：`ros2 topic bw` 显示共享内存传输、无 UDP 回环中断增长
- **数据落卡**：这三组数字就是 agnocast 对照的 baseline

## 5. 第三步：agnocast A/B

### 5.1 重编（A/B 各一次，之后切换零重编）

```bash
rm -rf build/eqm5_camera            # ⚠ 票 08 实证坑：门控/导出变化不触发下游
                                    #   重新 configure，不清缓存会用旧配置链接
colcon build --symlink-install \
  --packages-select eqm5_camera \
  --cmake-args -DEQM5_AGNOCAST=ON
```

- 编译期若报 wrapper 宏/头文件不匹配 → 按 §6 核对清单调整
  `src/eqm5_camera/src/agnocast_transport.hpp`（agnocast 触点全部隔离在这一个文件）

### 5.2 A/B 对照（同一二进制，切 env 即切路径）

```bash
# A 组（DDS 基线）：ENABLE_AGNOCAST 不设
ENABLE_AGNOCAST=  ros2 launch eqm5_camera camera.launch.py format:=raw mask:=11 fps_cap:=10

# B 组（agnocast）：同一二进制只切 env
ENABLE_AGNOCAST=1 ros2 launch eqm5_camera camera.launch.py format:=raw mask:=11 fps_cap:=10
```

- [ ] 节点日志确认传输路径选择（agnocast_runtime_enabled 的选择会体现在行为上：
      `ros2 topic info -v` 看 publisher 的 rmw 层/端点类型）
- [ ] `ros2 topic bw` + `ros2 topic hz`：B 组与 A 组吞吐持平（≠0）
- [ ] `tegrastats` 60s：B 组 CPU 下降（预期 0.1~0.2 核量级来自 DDS 税消失）
- [ ] 感知/桥侧收到帧：A2R 桥使 DDS 订阅者可见 agnocast 话题（票 08 e2e 已证桥工作）
- [ ] **端到端时延**（有条件则用录包时间戳差）：B 组不应劣于 A 组

### 5.3 通过判据汇总

| 项 | 判据 |
|---|---|
| 功能 | B 组 7 路（或掩码路数）话题全部有帧，hz 稳定 ≈ fps_cap |
| 正确性 | agnocast 帧与 DDS 帧逐字节一致（同一帧源抽帧 md5 对比；RGB 色序守卫自检通过） |
| 性能 | B 组 CPU ≤ A 组（量化差值入票）；无 SHM 池耗尽告警刷屏 |
| 稳定性 | ≥60s 长稳无停帧（重点 8~10s 段，沿用修改⑤口径） |

## 6. 上车核对清单（wrapper API，本机无法验证的两处）

`src/eqm5_camera/src/agnocast_transport.hpp` 内两处标注 ⚠ 的代码，对照车端
`src/core/autoware_core/common/autoware_agnocast_wrapper/README.md` 与
agnocast 头文件核对：

- [ ] **① 包含路径**：`#include "agnocast/agnocast.hpp"` 是否为 wrapper/agnocast
      包实际导出路径（否则改 include 或 CMake include 目录）
- [ ] **② 三行 API**：`agnocast::create_publisher<MsgT>(topic, qos)` /
      `pub->borrow_loaned_message()` / `pub->publish(std::move(loaned))` 的
      签名（QoS 参数形态、借出返回类型、publish 移动语义）——**不一致时只需改
      `agno_detail` 命名空间内三行**，工厂与接口不动
- [ ] **③ 构建接入**：`autoware_agnocast_wrapper_setup()` CMake 函数名与调用位置
      （wrapper README "Build modes" 节）
- [ ] **④ camera_info 走 DDS 的决定**：确认感知消费端不需要 camera_info 也走
      agnocast（当前口径：小消息恒 DDS，经桥互通）

## 7. 票 14 复测卡（TF 修复随 0.53 到位后闭环）

- 复用 `dual_compare` 双链对照方法论（票 14 实证记录同款）：
  CPU 链 + CUDA 链并行，同 bag 同 TF 源
- 通过判据：CUDA 链四路 `status=0`、点数与 CPU 链同量级（17-35 万）、
  无 `transformed_raw_points is nullptr` 刷屏、空间签名非本地系
- 通过后：票 14 关闭，GPU 迁移解除 P1，相机 GPU 转换（§0 第③步）立项

## 8. 回滚路径

| 层 | 回滚方式 | 代价 |
|---|---|---|
| 运行期 | `ENABLE_AGNOCAST` 不设（或 =0） | 零，同一二进制切回 DDS |
| 编译期 | `-DEQM5_AGNOCAST=OFF` 重编（**记得清 build/eqm5_camera**） | 一次重编 |
| 容器 | 相机回宿主机跑（`ros2 launch eqm5_camera ...` 宿主直起） | 重做跨容器 SHM 对齐 |

## 9. 已知边界（勿在测试中误判）

1. **门控 OFF 的二进制里没有 agnocast 代码**——`ENABLE_AGNOCAST=1` 无效是正常现象
2. **camera_info 恒走 DDS**（小消息 + A2R/R2A 桥互通，见 agnocast_transport.hpp 头注释）
3. **agnocast SHM 池耗尽 = 丢本帧**（与帧池满同策略），表现为 hz 低于 cap——
   先查 agnocastd 与池配置，不要先怀疑采集链
4. **jpeg 链的文件名传戳、raw 链的帧池行为在两条传输路径下完全相同**——
   传输切换不改变采集/限流/时间戳语义
