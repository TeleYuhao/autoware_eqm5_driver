# 04: 关闭空转的 image_transport_decompressor 实例

**Status:** ready-for-agent

**问题（2026-11-05 配置实查）：** 链路里存在两组"订阅不存在的输入话题"
的空转解压节点：
- `yolox.launch.xml`（基础树）`use_decompress=true` 默认：每路检测再挂
  一个 decompressor，订阅 `image_rect_color/compressed`——EQM5 无此话题
- TL 链 `enable_image_decompressor=true`：订阅 `image_raw/compressed`——同样无输入

实际干活的是 `eqm5_camera_decompress.launch.py` 的 5 实例（检测 3 路
→ image_rect_color；红绿灯 2 路 → image_raw）。空转实例白占节点与
DDS 匹配开销。

**Scope：**
- [x] 调查结论（2026-11-05）：**overlay 无法关闭这两个开关**——arg 链路不存在：
  - yolox 侧：`camera_2d_detector.launch.xml` include `yolox.launch.xml` 时不传
    `use_decompress`（上游默认 true），中间层无一声明该 arg
  - TL 侧：`perception.launch.xml` include `traffic_light.launch.xml` 时同样不传
    `enable_image_decompressor`（默认 true）
  - ROS2 include 传未声明的 arg 会直接报错，overlay 侧无从下手
- [x] 决策：**不改上游基础树**。空转节点订阅不存在的话题 → 零解码工作量，
  仅剩进程驻留开销（每节点数 MB 内存），为此在 /home/nvidia/autoware 制造
  上游分叉（每次 pull 上游都要重放补丁）不值。维持现状。
- [ ] （可选，低优先）若未来向 autoware upstream 提 PR 让 arg 链可传，再回来关
- [ ] 上车启动后 `ros2 node list` 确认 5 实例 decompressor 正常出图（随其他
      上车票顺带）

**Blocked by:** 无

## Comments

**2026-11-05 创建。** 改动位置（仓外 overlay）：`/home/nvidia/autoware_eqm5/
eqm5_description/src/autoware_launch/autoware_launch/launch/components/
tier4_perception_component.launch.xml`。注意基础树 `/home/nvidia/autoware/src/
launcher/autoware_launch/tier4_universe_launch/` 不要动（上游对齐用）。
真正想省的 CPU 大头在 decompressor×3 本身——待 03（相机 10Hz）生效后
观察；raw 发布链路（camera_drive `ef9576f`）上车验证通过后，这 5 实例
整体下岗才是终局（另行立票于上车验证后）。
