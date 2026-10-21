#!/usr/bin/env bash
# ARS408 上车一站式检查+启动（车机，需 sudo）。
# 1) 起接口  2) 3s 抓帧验证 0x60A-0x60E 在线  3) 启动驱动  4) 查话题
# 环境变量：CAN_IF（默认 can1，PDF：毫米波在 can1）  BITRATE（默认 500000）
#           UDP_PORT（若走 CANET 桥，设为端口号则跳过 SocketCAN 直接起驱动）
set -euo pipefail

CAN_IF="${CAN_IF:-can1}"
BITRATE="${BITRATE:-500000}"

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
workspace="$(cd "$here/../../.." && pwd)"

if [ -z "${UDP_PORT:-}" ]; then
  echo "== [1/4] 起接口 $CAN_IF @ ${BITRATE}bit/s"
  sudo ip link set dev "$CAN_IF" down 2>/dev/null || true
  sudo ip link set dev "$CAN_IF" up type can bitrate "$BITRATE"
  ip -details link show "$CAN_IF"

  echo "== [2/4] 抓 3 秒帧，确认 ARS408 目标帧在线"
  sample="$(
    timeout 3 stdbuf -oL candump "$CAN_IF" 2>/dev/null |
      grep -E '\b6[01][ABCDE]\b' | head -10 || true
  )"
  if [ -n "$sample" ]; then
    printf '%s\n' "$sample"
    echo "ARS408 目标帧在线"
  else
    echo "!! 未见 0x60A-0x60E：检查雷达供电/接线；若实际是 CANET 桥则 UDP_PORT=<端口> 重跑"
    echo "!! 定位工具：bash ../eqm5_ultrasonic/scripts/find_uss.sh（ID 普查同样适用于毫米波）"
    exit 1
  fi
else
  echo "== [1/4] CANET UDP 模式，绑定 udp://${UDP_PORT}（无需起 SocketCAN）"
fi

echo "== [3/4] 启动驱动"
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
if [ -f "$workspace/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "$workspace/install/setup.bash"
fi
if [ -n "${UDP_PORT:-}" ]; then
  ros2 launch eqm5_ars408 ars408.launch.py &
else
  ros2 launch eqm5_ars408 ars408.launch.py &
fi
launch_pid=$!
sleep 5

echo "== [4/4] 话题检查"
ros2 topic hz /sensing/radar/front/sensorradar --window 20 &
hz_pid=$!
sleep 5
kill "$hz_pid" 2>/dev/null || true
timeout 5 ros2 topic echo /sensing/radar/front/sensorradar --once | head -25 || echo "(5 秒内无目标帧——雷达可能输出 cluster 而非 object，见 config 注释)"
kill "$launch_pid" 2>/dev/null || true
wait "$launch_pid" 2>/dev/null || true
echo "vehicle_test 完成。手动观察：ros2 topic echo /sensing/radar/front/sensorradar"
