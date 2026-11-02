#!/usr/bin/env bash
# ARS408 上车一站式检查+启动（车机，需 sudo）。
# 1) 起接口  2) 3s 抓帧验证 0x201/0x60x/0x61x 在线  3) 启动驱动  4) 查话题
# 环境变量：CAN_IF（默认 can1，PDF：毫米波在 can1）  BITRATE（默认 500000）
set -euo pipefail

CAN_IF="${CAN_IF:-can1}"
BITRATE="${BITRATE:-500000}"

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
workspace="$(cd "$here/../../.." && pwd)"

echo "== [1/4] 起接口 $CAN_IF @ ${BITRATE}bit/s"
sudo ip link set dev "$CAN_IF" down 2>/dev/null || true
sudo ip link set dev "$CAN_IF" up type can bitrate "$BITRATE"
ip -details link show "$CAN_IF"

echo "== [2/4] 抓 3 秒帧，确认 ARS408 状态帧/目标帧在线"
sample="$(
  timeout 3 stdbuf -oL candump "$CAN_IF" 2>/dev/null |
    grep -E '\b(201|6[01][ABCDE])\b' | head -10 || true
)"
if [ -n "$sample" ]; then
  printf '%s\n' "$sample"
  echo "ARS408 帧在线（0x201 状态 / 0x600+0xA~E 前向 / 0x610+0xA~E 后向）"
else
  echo "!! 未见 0x201/0x60x/0x61x：检查雷达供电/接线/波特率"
  echo "!! 只有 0x601-0x609 cluster 的话，雷达是 cluster 输出，需发 0x200 切回 object"
  exit 1
fi

echo "== [3/4] 启动驱动（含 ros2_socketcan 接收端）"
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
if [ -f "$workspace/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "$workspace/install/setup.bash"
fi
ros2 launch pe_ars408_ros ars408.launch.py can_interface:="$CAN_IF" &
launch_pid=$!
sleep 5

echo "== [4/4] 话题检查"
ros2 topic hz /sensing/radar/front/objects --window 20 &
hz_pid=$!
sleep 5
kill "$hz_pid" 2>/dev/null || true
timeout 5 ros2 topic echo /sensing/radar/front/objects --once | head -25 ||
  echo "(5 秒内无目标——先看 candump 是否有 0x201 状态帧：官方解析器要求先收到 0x201 才发布)"
kill "$launch_pid" 2>/dev/null || true
wait "$launch_pid" 2>/dev/null || true
echo "vehicle_test 完成。手动观察：ros2 topic echo /sensing/radar/front/objects"
