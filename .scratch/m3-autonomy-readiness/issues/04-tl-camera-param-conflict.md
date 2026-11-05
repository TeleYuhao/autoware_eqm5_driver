# 04: 红绿灯相机参数覆盖冲突——wrapper 默认 [camera_01] 压掉 overlay [camera_04, camera_02]

**Status:** ready-for-agent

**问题（2026-11-05 配置调查发现）：** 同一参数两处默认值并存且不一致：
- overlay 感知组件（较新，2026-11-04）：`traffic_light_recognition/camera_namespaces=[camera_04, camera_02]`
- 顶层 `autoware_eqm5.launch.xml` wrapper：默认 `[camera_01]`，**CLI 未传参时 wrapper 会覆盖 overlay 的新值**

后果：不传 CLI 参数启动时，红绿灯识别吃的是 camera_01 的图像流——与
overlay 的预期（camera_04/02 为红绿灯相机）不符，相机画面是否对得上看
现场接线。

**Scope：**
- [ ] 核实现车红绿灯相机物理接线（哪几路真的对着信号灯）
- [ ] 把 wrapper 默认值与 overlay 对齐（或删除 wrapper 处的覆盖让 overlay 生效）
- [ ] 上车验证 `/perception/traffic_light_recognition/*` 话题内容与实际灯色一致

**Blocked by:** 无（改动文件在 eqm5_description 仓，见 Comments）

## Comments

**2026-11-05 创建：** 文件位置：`/home/nvidia/autoware_eqm5/eqm5_description/src/
eqm5_vehicle_launch/eqm5_vehicle_launch/launch/autoware_eqm5.launch.xml`（容器内
`/home/eqm5/description/...`）。eqm5_description 是独立目录（非本驱动仓），
改动不在本仓 git 内，需在该目录自行提交/备份。
