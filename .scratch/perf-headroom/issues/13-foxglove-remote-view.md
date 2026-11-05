# 13: Foxglove 远程查看通道——另一台电脑实时看车端话题

**Status:** done（2026-11-05 晚上线；重启容器后需重启桥）

## 连接方式（另一台电脑）

1. 电脑装 Foxglove Studio（https://app.foxglove.dev 或桌面版）
2. Open connection → **Foxglove Bridge** → 地址填
   **ws://192.168.31.202:8765**（车机 eth0 办公网 IP）
3. 左侧面板按需添加话题面板（Map/Plot/Raw/Image/3D）

## 服务端（车机）

- 容器内 `ros-humble-foxglove-bridge 3.6.0`（apt 装入，本次新增）
- 启动命令（桥挂掉/容器重启后执行）：
  ```bash
  docker exec -d autoware-eqm5 bash -c 'set +u; source /opt/ros/humble/setup.bash; set -u; export CYCLONEDDS_URI=; ros2 daemon stop >/dev/null 2>&1; exec ros2 run foxglove_bridge foxglove_bridge --port 8765 --address 0.0.0.0'
  ```
- 验证：`ss -tln | grep 8765`（0.0.0.0 监听）+ TCP 可达测试 ✓（2026-11-05 实测）
- host 网络模式 → 端口直接暴露在局域网，无需端口映射

## 资源占用警示（CPU 饱和现状下必读）

- 桥本身空载 ~0 CPU；**客户端订阅才产生序列化负载**——大消息
  （pointcloud/cuda ~5.7MB、rgb8 图像 6.2MB）订阅一个就是 ~6MB/帧的
  WebSocket 序列化，在 12 核饱和机器上会加剧饥饿
- **使用纪律：Foxglove 里按需订阅、看完即关**；看全链状态优先用
  小消息话题（/diagnostics、/perception/.../objects、debug/processing_time_ms）
- 深度调优（如限频订阅）待实际使用后按需做

## Blocked by: 无

## Comments

**2026-11-05 创建并上线。** 来源——用户目标"用 foxglove 把消息转发出来，
支持另一台电脑看这边的内容"。
