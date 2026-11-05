# E1 v8 结果 + 雷达链回放断流根因（2026-11-06 凌晨）

**v8（清场后干净机 + voxel 0.1）对照：**

| 指标 | v6(污染+0.05) | v7(污染+0.1) | **v8(干净+0.1)** |
|---|---|---|---|
| camera_01 rect_color | 1.80Hz | 0.49Hz | **5.66Hz**（输入的 91%） |
| tracking/objects | 3.03Hz | 0.67Hz | **6.59Hz** |
| 播放中段 CPU 12 核 | 95.0% | 97.8% | **81.0%** |
| RAM | 16.4GB | 20.9GB | **13.6GB** |
| 雷达 concatenated | 0 | 0 | **仍为 0** |

**去污染 = 相机链 91% 吞吐 + CPU -14 点 + RAM -3GB**——孤儿栈是此前
饥饿与假饱和的主犯。

## 雷达链回放断流：已隔离为两个叠加的具体缺陷

1. **畸变校正器加载即崩（实证）**：受控直启
   `pointcloud_preprocessor.launch.py` → 4 个
   `distortion_corrector_node` 全部 constructor 异常：
   `Statically typed parameter 'timestamp_mismatch_fraction_threshold'
   must be initialized`——生效参数文件
   `common_sensor_launch/config/distortion_corrector_node.param.yaml`
   缺该参数（install 版实测内容无此项）。**修复 = 参数文件补
   timestamp_mismatch_fraction_threshold: 0.01**（cuda 同名参数既有
   0.01 先例）。注意：校正器加载成功后回放仍需
   twist_with_covariance（vehicle_velocity_converter 依赖
   /vehicle/status，回放缺失 → 或需 use_distortion_correction:=false，
   lidar.launch.xml 默认即 false）

2. **全栈模式传感链发射不全（待查）**：v8 全栈只加载了 3 个传感节点
   （front crop_self/crop_mirror + concat），受控直启同文件发出 13 个
   （四路 crop×2/ring + concat）。全栈经
   tier4_sensing_component → sensor_kit sensing.launch.xml →
   lidar.launch.xml → pointcloud_preprocessor.launch.py 的 include
   链，与直启的参数流差异待查（疑 lidar.launch.xml 旧参数门控）。
   **这直接解释回放雷达链零输出**——rear/left/right 无链，
   concat 四路输入凑不齐。

## 污染事件记录（2026-11-06 凌晨）

E1 脚本清理不完整（漏独立节点）→ v5/v6/v7 三代孤儿栈累积
（~140 进程点名清杀），v7 的 A/B 结论因污染作废。脚本清理已
改为全覆盖 kill 列表 + foxglove 桥自恢复。

## 下一步（明日晨）

- [ ] 补畸变参数 → 受控直启复验 4 校正器加载成功
- [ ] 排查全栈传感链发射不全（lidar.launch.xml 参数门控）
- [ ] v9 干净回放：雷达链 0→? 为票 10 DDS A/B 与 voxel 0.1 的
      可信对照点
- [ ] 上车批照旧（真车 tegrastats 裁决饱和度）

## 2026-11-06 00:58 v9 补充（干净机+参数修复后）

- 直启 lidar.launch.xml（launch_driver:=false）：**13 传感节点全部加载 ✓**
  （四路 crop×2/ring + concat，distortion 按链路参数 false 不发射）
- 直启 pointcloud_preprocessor.launch.py：**17 节点全载（含修复后的
  4 个畸变校正器 ✓✓ 参数修复生效）**
- **但 v9 全栈仍只发射 3 个传感节点**（front crop×2 + concat）——
  与直启形成稳定复现的差异，v5→v9 五轮一致
- v9 期间直测：raw_ex 6.72Hz、self_cropped/mirror_cropped 有流
  （front 裁剪链活着）→ 断点在 ring_outlier 之后的 before_sync
  （rear/left/right 无链 + front 无 ring → concat 永远凑不齐）
- v9 probe 终值修正（此前读的是运行中未刷新表）：相机 rect_color
  4.18Hz / image_raw 3.92Hz / tracking 5.64Hz——相机链活但比 v8
  (5.66Hz) 低 ~25%，与回放慢于实时互相纠缠；"probe 全零"系中途
  误读，撤销该项待查
- **结论：3/13 发射异常是雷达链断流总根因，隔离在
  tier4_sensing_component → sensing.launch.xml → lidar.launch.xml
  → pointcloud_preprocessor.launch.py 的 include/参数流里；
  直启等价物已验证可载满 13 节点。晨间任务：沿 include 链逐级
  二分（先直启 sensing.launch.xml，再 tier4_sensing_component），
  修复后 v9b 重测**

## 2026-11-06 03:15 L1 分层回放（按消息计费第一份实证）

**配置**：仅传感链 13 节点直启（lidar.launch.xml, distortion off）+
同 bag 墙钟播放 + perf_probe 600s + 容器 ticks 采样。产物
`sensor_logs/l1_voxel01_20261106_031541/`。

| 指标 | L1 实测 | 对照 |
|---|---|---|
| 传感节点加载 | **13/13 ✓** | 全栈模式 0-3 |
| concatenated/pointcloud 峰值 | **10.2Hz**（=输入率，零丢失） | 全栈恒 0 |
| concatenated 600s 总量 | 3209 条（5.35Hz 均值，偶发秒级停顿：cyclic 峰值 6.9s） | — |
| **传感链整链 CPU** | **0.47 核**（container ticks 30390/644s，处理 4 路雷达输入 ~25.8k 云 + 3.2k 输出） | 全栈估 1 核（污染+并发） |
| 每输入云消息计费 | **~11.8ms CPU/条**（四路合计） | 首次有数 |
| 机器总体 | 12 核仍 86-100%（bag player + 内核态 DDS + 未归账） | 待 /proc/stat 分列 |

**结论**：①雷达链完全健康，L1 = 可信测量台；②整链 0.47 核远低于此前
全栈估计——**传感链不是 CPU 大户，大户在全栈的其余部分**（本地化/
规划/system 空转 + 内核态序列化）——与"裁剪栈后 0.096×实时仍 100% CPU"
互相印证，进一步坐实"减总负载要看非传感分支"；③concat 偶发 2.7s
processing 停顿是新观察项（allocator？四云对齐瞬时负载？），入票 12 POC
观察清单。

**票 12 CUDA POC 启动**：三 patch 已应用至 universe 源树（13157/13287/
13318 顺序叠加，git apply 干净），Release 重建进行中。
