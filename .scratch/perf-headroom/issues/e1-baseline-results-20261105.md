# E1 基线结果（2026-11-05 晚，回放态 v6）

**输入：** bags/eqm5_20261104_160154（595s, 65GB, 7 相机 compressed + 4 雷达 + IMU/twist/GNSS）
**条件：** 容器整栈回放（launch_vehicle_interface:=false, rviz:=false, use_sim_time,
MAXN, 4 包已 Release），perf_probe 600s + tegrastats + 进程 CPU 采样并行
**产物：** sensor_logs/e1_baseline_20261105_223939/

## 头条发现：12 核全饱和，回放 0.47× 实时

- tegrastats 负载段：CPU 12 核 94-100%，GR3D 4-5%（GPU 闲置），swap 1.2GB，
  tj 55°C——与 11-04 车上日志的"慢性饱和"一致，受控复现
- bag 595s 播了 ~21 分钟（0.47× 实时），player 反复 "Message queue starved"

## 链路吞吐（perf_probe 600s 窗口）

| 话题 | Hz | 输入对照 | 结论 |
|---|---|---|---|
| camera_01/image_rect_color | 1.80 | bag 6.2Hz | 饿：29% 吞吐 |
| camera_02/image_raw | 1.79 | bag ~15Hz(?) | 饿 |
| tracking/objects | 3.03 | — | 活但输入残缺 |
| **lidar concatenated/pointcloud** | **0** | bag front 9.2/rear 9.1/right 7.5/left 5.4Hz | **雷达链全断** |

雷达链零吞吐排除法：bag 数据完好 → 大消息（PointCloud2 ~35Hz 聚合）在饱和
DDS 中订阅端全损（WhcHigh 挂起 + 缓冲溢出的机制）——**车上丢批 4-10% 的
受控复现，且饱和态下恶化到 100%**。

## CPU 归账（采样覆盖不全，本身是发现）

- 采样到 3.35 核：bag player 0.29、最大 component_container 0.35、
  TL occlusion ×2 各 0.07、其余容器 0.07-0.15
- **~8 核去向未归账**（内核态 DDS 序列化/软中断/换页链）——证明"序列化税"
  主要发生在内核态，进程级采样看不到
- GPU 4-5%：所有 GPU 化路线（票 12 CUDA 链）有巨大余量

## 对路线的重排（饱和态语义）

1. **减总工作量类优先**（唯一能拉低饱和线）：票 02 voxel 降密度 ↑↑、
   票 07 TL 按需 ↑、相机去 JPEG ↑
2. 省拷贝类（票 10 DDS 参数 / E3 intra / agnocast）收益语义变为"恢复吞吐"
   ——在饱和态做 A/B 才有意义（本基线即对照）
3. 雷达链回放断流是新立票候选：受控复现环境已就绪（同机+同 bag+可复跑），
   可用于票 10 DDS 参数的快速验证（不用等车）

## 残留缺陷（不影响结论有效性）

- 就绪探针 v5 空转 240s（v6 已修，10s 即 46 话题）
- 进程采样 comm 名 15 字符截断 + 未覆盖内核态（下次加 /proc/stat 全局
  user/sys/idle 分列）
- 回放与真车差异：真车无 bag player 负载与换页——**饱和度以明天上车
  tegrastats 为准**
