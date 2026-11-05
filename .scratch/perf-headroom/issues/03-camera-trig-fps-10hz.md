# 03: 相机硬件触发帧率 15Hz → 10Hz

**Status:** ready-for-agent（配置改动本轮完成；生效需上车 init，见下）

**背景（2026-11-05 用户决策）：** 检测/红绿灯推理、JPEG 解压、DDS 传输
全链与相机帧率线性相关；10Hz 与激光雷达 100ms 周期对齐，检测时延
67ms→100ms 对感知并非劣势。硬件触发已从旧值 30 降到 15（此前一轮），
本轮再降到 10。

**Scope：**
- [x] `camera_drive/cfg/hb_j5dev.json`：`global.trig_fps` 与 7 路 `port_N.fps`
      15 → 10（本轮完成）
- [ ] **上车**：`./tztek_camera.sh init` 重初始化后 `ros2 topic hz` 核对 7 路
      compressed 均为 ~10Hz；再核检测/红绿灯推理 CPU/GPU 占用变化
- [ ] 上车核对 `image_number=3` 三路（camera_01/02/04）检测跟踪表现无退化
      （bytetrack track_buffer_length=30 按 15Hz 调的，10Hz 下等效时长 3s→2s，
      需观察丢跟踪现象，必要时调大 buffer）

**Blocked by:** 无（改动部分）；生效项需实车

## Comments

**2026-11-05 创建。** 配置来源：`camera_drive/camera_drive_ros2_修改说明.md`
（文档明确：帧率只能在硬件触发层改，软件限流无现成逻辑；改后必须
`./tztek_camera.sh init`）。bytetrack 参数随帧率的适配项是本票新增发现。
