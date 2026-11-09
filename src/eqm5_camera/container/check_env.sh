#!/usr/bin/env bash
# =============================================================================
# eqm5_camera 容器环境自检（上车测试前在【容器内】跑一次，退出码即结果）
#
# 核对项：设备可见性/权限、tz_gpio、i2c 模块、SDK 库、DDS SHM 线索、agnocast 状态。
# 前提：宿主机已跑过 scripts/setup_env.sh（udev+systemd），容器 privileged 且共享 /dev。
# =============================================================================
set -u
FAIL=0
ok()  { echo "  [OK]   $*"; }
bad() { FAIL=$((FAIL+1)); echo "  [FAIL] $*"; }
warn(){ echo "  [WARN] $*"; }
check() { if eval "$2" >/dev/null 2>&1; then ok "$1"; else bad "$1"; fi; }

echo "== 设备节点 =="
check "/dev/video* 可见"        "ls /dev/video* >/dev/null 2>&1"
check "/dev/video* 可写"        "[ -w \"\$(ls /dev/video* | head -n 1)\" ]"
if ls /dev/gmslcam* >/dev/null 2>&1; then
    check "/dev/gmslcam* 可写"  "[ -w \"\$(ls /dev/gmslcam* | head -n 1)\" ]"
else
    warn "/dev/gmslcam* 不存在（serdes 初始化前可出现，起节点后复查）"
fi

echo "== tz_gpio 电源节点（reset_power 需要） =="
if ls /sys/class/tz_gpio/*-power/value >/dev/null 2>&1; then
    check "tz_gpio 电源节点可写" "[ -w \"\$(ls /sys/class/tz_gpio/*-power/value | head -n 1)\" ]"
else
    warn "tz_gpio 节点不存在（驱动加载后出现）"
fi

echo "== 内核模块 =="
check "i2c-mux-pca954x 已加载" "lsmod | grep -qw i2c_mux_pca954x"
if lsmod | grep -qw agnocast; then
    ok "agnocast 内核模块已加载"
else
    warn "agnocast 内核模块未加载（走 DDS 路径无影响；agnocast A/B 前必须加载）"
fi

echo "== SDK 与配置 =="
check "vendored SDK 主库在包内" \
    "ros2 pkg prefix eqm5_camera >/dev/null 2>&1 && [ -e \"\$(ros2 pkg prefix eqm5_camera)/share/eqm5_camera/sdk/lib/libgeaccam.so\" ]"
check "配置 hb_j5dev.json 在包内" \
    "[ -e \"\$(ros2 pkg prefix eqm5_camera)/share/eqm5_camera/config/hb_j5dev.json\" ]"

echo "== DDS / agnocast 运行环境 =="
if [ -n "${CYCLONEDDS_URI:-}" ]; then
    ok "CYCLONEDDS_URI 已设置（与 Autoware 栈同源才走同一 SHM 域）"
else
    warn "CYCLONEDDS_URI 未设置——容器内若 Autoware 栈设了而本节点没设，SHM 域不一致会退化 UDP"
fi
if [ -n "${ENABLE_AGNOCAST:-}" ]; then
    ok "ENABLE_AGNOCAST=$ENABLE_AGNOCAST"
else
    warn "ENABLE_AGNOCAST 未设（缺省走 DDS 路径）"
fi
pgrep -x agnocastd >/dev/null 2>&1 && ok "agnocastd 在运行" || warn "agnocastd 未运行（agnocast A/B 前必须启动）"

if [ "$FAIL" -eq 0 ]; then
    echo "== check_env 通过 =="
else
    echo "== check_env 有 $FAIL 项失败，先解决再起节点 =="
fi
exit "$FAIL"
