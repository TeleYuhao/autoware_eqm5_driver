#!/usr/bin/env bash
# =============================================================================
# eqm5_camera 一次性系统准备（装车/升级 SDK 后由管理员跑一次，需 sudo）
#
# 做三件事：
#   1. udev 规则：/dev/video* /dev/gmslcam* /dev/ttyTHS* /dev/ttysWK* 授权给运行用户
#      （旧 tztek_camera.sh 每次启动 sudo chown 的等价物，改为开机自动生效）
#   2. 开机 oneshot 服务：tz_gpio 相机电源 sysfs 节点授权（udev 对 sysfs 时机不可靠）
#      + i2c-mux-pca954x 模块加载（旧 tztek_camera.sh 每次启动执行的 modprobe）
#   3. 本机立即生效（不重启也可直接起相机）
#
# 注意：库不再拷贝 /usr/lib——新节点的 SDK 库解析由 launch 注入 LD_LIBRARY_PATH
# 完成；旧 camera_drive demo 仍走 tztek_camera.sh 自带的拷贝逻辑，互不影响。
# =============================================================================
set -euo pipefail

if [ "$(id -u)" -ne 0 ]; then
    echo "错误: 请用 sudo 运行（需要写 /etc/udev/rules.d 与 systemd 单元）" >&2
    exit 1
fi
RUN_USER="${SUDO_USER:-nvidia}"

# --- 1. udev 规则：设备节点授权（插入/重启后自动生效） ---
cat > /etc/udev/rules.d/90-eqm5-camera.rules <<EOF
# EQM5 GMSL 相机设备节点授权（由 eqm5_camera/scripts/setup_env.sh 安装）
KERNEL=="video*",   OWNER="${RUN_USER}", MODE="0660"
KERNEL=="gmslcam*", OWNER="${RUN_USER}", MODE="0660"
KERNEL=="ttyTHS*",  OWNER="${RUN_USER}", MODE="0660"
KERNEL=="ttysWK*",  OWNER="${RUN_USER}", MODE="0660"
EOF

# --- 2. 开机授权服务：tz_gpio sysfs 电源节点 + i2c-mux 模块 ---
install -m 0755 /dev/stdin /usr/local/sbin/eqm5-camera-perms <<'PERMS'
#!/usr/bin/env bash
# eqm5_camera 设备权限/模块开机准备（由 eqm5-camera-setup.service 调用）
modprobe i2c-mux-pca954x 2>/dev/null || true
for v in /sys/class/tz_gpio/camera_*-power/value /sys/class/tz_gpio/dser_*-power/value; do
    [ -e "$v" ] && chmod 0666 "$v"
done
exit 0
PERMS

cat > /etc/systemd/system/eqm5-camera-setup.service <<'UNIT'
[Unit]
Description=EQM5 camera sysfs permissions & i2c-mux module load
[Service]
Type=oneshot
ExecStart=/usr/local/sbin/eqm5-camera-perms
RemainAfterExit=yes
[Install]
WantedBy=multi-user.target
UNIT
systemctl daemon-reload
systemctl enable eqm5-camera-setup.service >/dev/null

# --- 3. 本机立即生效 ---
udevadm control --reload-rules
udevadm trigger 2>/dev/null || true
modprobe i2c-mux-pca954x 2>/dev/null || true
for v in /sys/class/tz_gpio/*-power/value; do
    [ -e "$v" ] && chmod 0666 "$v"
done || true

echo "eqm5_camera setup 完成（udev + systemd oneshot 已装，本机已生效）"
echo "启动相机: ros2 launch eqm5_camera camera.launch.py"
