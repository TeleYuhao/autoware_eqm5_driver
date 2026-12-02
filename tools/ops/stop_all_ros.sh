#!/usr/bin/env bash
# =============================================================================
# 一键关闭所有 ROS 节点（容器/宿主机均可执行，各自清各自的进程树）
#
# 覆盖：launch 进程、全部驱动节点、component_container、robot_state_publisher、
#       socket_can、授时门、ros2 daemon（防陈旧缓存）、discovery agent、
#       ros2 CLI 探针残留
# 用法：bash tools/ops/stop_all_ros.sh
# 退出码：0 = 清空确认；非 0 = 仍有残留（再跑一遍或手动排查）
# =============================================================================
pkill() { /usr/bin/pkill "$@"; }  # 显式路径，防止 shell 函数遮蔽

# 第一波 TERM（launch 优雅收尾，子进程随之退出）
pkill -f '[r]os2 launch' 2>/dev/null
pkill -f '[r]os2 bag play' 2>/dev/null
sleep 3

# 第二波 KILL 兜底（节点 + 基础设施 + 探针残留）
pkill -9 -f '[t]ztek_camera_node' 2>/dev/null
pkill -9 -f '[i]ns570d_node' 2>/dev/null
pkill -9 -f '[v]anjee_ros_wrapper_node' 2>/dev/null
pkill -9 -f '[a]rs408' 2>/dev/null
pkill -9 -f '[c]an_board_driver_node' 2>/dev/null
pkill -9 -f '[c]omponent_container' 2>/dev/null
pkill -9 -f '[r]obot_state_publisher' 2>/dev/null
pkill -9 -f '[s]ocket_can' 2>/dev/null
pkill -9 -f '[t]imesync_gate' 2>/dev/null
pkill -9 -f '[d]iscovery_agent' 2>/dev/null
pkill -9 -f '[r]os2-cli' 2>/dev/null
pkill -9 -f '[r]os2 topic' 2>/dev/null
pkill -9 -f '[r]os2 topic' 2>/dev/null
pkill -9 -f '[r]os2 bag' 2>/dev/null
sleep 1

# ros2 daemon（陈旧缓存坏图，AGENTS 三件套之三）
ros2 daemon stop >/dev/null 2>&1

# 确认
LEFT="$(pgrep -cf '[r]os2 launch|[t]ztek_camera_node|[i]ns570d_node|[v]anjee_ros_wrapper_node|[a]rs408|[c]an_board_driver_node|[c]omponent_container|[r]obot_state_publisher|[d]iscovery_agent' 2>/dev/null)"
[ -z "$LEFT" ] && LEFT=0
if [ "$LEFT" -eq 0 ]; then
  echo "已全部关闭（剩余 ROS 进程: 0）"
  exit 0
else
  echo "仍有 $LEFT 个残留："
  pgrep -af '[r]os2 launch|[t]ztek_camera_node|[i]ns570d_node|[v]anjee_ros_wrapper_node|[a]rs408|[c]an_board_driver_node|[c]omponent_container|[r]obot_state_publisher|[d]iscovery_agent' 2>/dev/null | grep -v pgrep
  exit 1
fi
