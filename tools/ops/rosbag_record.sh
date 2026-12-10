#!/usr/bin/env bash
# =============================================================================
# EQM5 全传感器录包脚本
#
# 用法(宿主机/容器内同一条命令, 自动识别上下文):
#   ./tools/ops/rosbag_record.sh                    # 全量 26 话题, 录到 bags/eqm5_<时间戳>, Ctrl+C 停止
#   ./tools/ops/rosbag_record.sh auto 600           # 自动命名, 录 600 秒自动停止
#   ./tools/ops/rosbag_record.sh auto 600 --core    # 仅回放测试必需话题(激光/IMU/GNSS/底盘), 不含相机毫米波
#   ./tools/ops/rosbag_record.sh /dir               # 自定义输出目录(按容器内路径解释)
#
# 2026-11-11 起全栈运行在 autoware-eqm5 容器内, 宿主机侧 DDS 收不到容器数据
# (11-09 实测 host 侧 hz=0), 录包必须容器内执行 —— 宿主机跑本脚本自动转发进容器。
# 回放测试验收: bag 里至少要有 4×lidar + imu×2 + gnss/fix + heading + /actuator;
# 相机链未起时 7 路 compressed 自动缺席(0 条), 不影响回放感知/定位链。
#
# 录制内容(26 个话题):
#   4× 激光雷达 pointcloud_raw_ex(Autoware 预处理输入)
#   IMU(/sensing/imu/imu_data, twist) + GNSS(fix, heading_deg)
#   底盘 /actuator
#   毫米波 front/rear ×objects(RadarTracks) + can_raw 原始帧
#   7× 相机 image/compressed + 6× camera_info(camera_07 无内参)
#
# 磁盘占用参考(2026-10-22 bag 实测: 40GiB/5.4min): 合计 ~127 MB/s ≈ 0.45 TB/小时
#   点云约占 3/4 | 相机约占 1/4 | 其余可忽略
#   丢帧判据(10-22 当天全栈同跑, 丢帧实为 CPU 竞争所致): 采集时勿起全栈;
#   录完核对 bag info 各路 count/duration: lidar/camera 应 ≥9Hz, 明显偏低即丢帧
#
# 说明:
#   - mcap 存储(单文件, 车机已装插件), 写盘缓冲 512MiB, 4GB 自动分片
#     (11-11 修正: 原 --max-cache-size 512 在 humble rosbag2 里是 512 字节而非 512MB,
#      该参数只认字节不带后缀; 536870912 = 512MiB, 双缓冲最坏占 1GiB 内存)
#   - 回放: ros2 bag play <目录>;  mcap 也可用 PlotJuggler/Fox 直接打开
#   - QoS 自适应: rosbag2 按发布端 QoS 订阅, BEST_EFFORT/transient_local 均可录
# =============================================================================
set -u

# ---- 宿主机侧: 自动转发进容器 (-t 分配 tty, 保证 Ctrl+C 能传到录包器优雅 finalize) ----
if [ ! -d /home/eqm5/driver/install ]; then
    if ! docker ps --format '{{.Names}}' 2>/dev/null | grep -qx autoware-eqm5; then
        echo "ERROR: 不在容器内且 autoware-eqm5 容器未运行, 无法录包"
        exit 1
    fi
    echo "宿主机侧: 转发进容器执行..."
    exec docker exec -t autoware-eqm5 bash /home/eqm5/driver/tools/ops/rosbag_record.sh "$@"
fi

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
BAG_DIR="${1:-auto}"
DURATION="${2:-0}"   # 秒; 0 = 录到 Ctrl+C
GROUP="${3:-}"       # --core = 仅回放测试必需话题

if [ "$BAG_DIR" = "auto" ]; then
    BAG_DIR="$WS_DIR/bags/eqm5_$(date +%Y%m%d_%H%M%S)"
fi
mkdir -p "$(dirname "$BAG_DIR")"

# 磁盘余量预检
FREE_GB=$(df -BG --output=avail "$(dirname "$BAG_DIR")" | tail -1 | tr -dc '0-9')
if [ "$FREE_GB" -lt 100 ]; then
    echo "WARN: 目标磁盘仅剩 ${FREE_GB}GB, 全量录制约 0.45TB/小时, 请确认!"
fi

set +u
source /opt/ros/humble/setup.bash
source "$WS_DIR/install/setup.bash"
set -u
# 修复: 这个纯消息包因 .catkin 布局未被 setup.bash 链入 AMENT_PREFIX_PATH,
# 缺了会导致录包器报 "unknown type" 而丢弃 /actuator
for p in common_msgs_humble; do
    [ -d "$WS_DIR/install/$p" ] && export AMENT_PREFIX_PATH="$WS_DIR/install/$p:$AMENT_PREFIX_PATH"
done

# 消息类型预检: radar_msgs/can_msgs 是宿主机 apt 包(容器里有、宿主机未必),
# 缺了录包器会静默丢弃 /sensing/radar/* 两路话题(2026-11-04 实录踩坑)
MISSING_PKGS=""
for p in radar_msgs can_msgs; do
    ros2 pkg prefix "$p" >/dev/null 2>&1 || MISSING_PKGS="$MISSING_PKGS $p"
done
if [ -n "$MISSING_PKGS" ]; then
    echo "ERROR: 以下消息包在当前环境解析不到:$MISSING_PKGS"
    echo "       录包器将丢弃 /sensing/radar/front|rear/objects 与 /sensing/radar/can_raw!"
    echo "       修复(宿主机): sudo apt install ros-humble-radar-msgs ros-humble-can-msgs"
    echo "       (容器内已自带; 若在容器外录包请先在宿主机装齐)"
    exit 1
fi

CORE_TOPICS=(
    /sensing/lidar/front/pointcloud_raw_ex
    /sensing/lidar/rear/pointcloud_raw_ex
    /sensing/lidar/left/pointcloud_raw_ex
    /sensing/lidar/right/pointcloud_raw_ex
    /sensing/imu/imu_data
    /sensing/imu/twist
    /sensing/gnss/fix
    /ins570d/heading_deg   # ins570d_node 用相对名发布, 未重映射(README 待修项); /sensing/gnss/heading_deg 实录 0 条
    /actuator
)

FULL_TOPICS=(
    "${CORE_TOPICS[@]}"
    /sensing/gnss/heading_deg
    /sensing/radar/front/objects
    /sensing/radar/rear/objects
    /sensing/radar/can_raw
    /sensing/camera/camera_01/image/compressed
    /sensing/camera/camera_02/image/compressed
    /sensing/camera/camera_03/image/compressed
    /sensing/camera/camera_04/image/compressed
    /sensing/camera/camera_05/image/compressed
    /sensing/camera/camera_06/image/compressed
    /sensing/camera/camera_07/image/compressed
    /sensing/camera/camera_01/camera_info
    /sensing/camera/camera_02/camera_info
    /sensing/camera/camera_03/camera_info
    /sensing/camera/camera_04/camera_info
    /sensing/camera/camera_05/camera_info
    /sensing/camera/camera_06/camera_info
)

if [ "$GROUP" = "--core" ]; then
    TOPICS=("${CORE_TOPICS[@]}")
else
    TOPICS=("${FULL_TOPICS[@]}")
fi

echo "输出: $BAG_DIR  (mcap, 4GB 分片)"
echo "话题: ${#TOPICS[@]} 个; Ctrl+C 优雅停止并 finalize"
[ "$DURATION" != "0" ] && echo "时长: ${DURATION}s 后自动停止"

if [ "$DURATION" != "0" ]; then
    timeout --signal=INT "$DURATION" \
        ros2 bag record -o "$BAG_DIR" -s mcap \
            --max-cache-size 536870912 --max-bag-size $((4 * 1024 * 1024 * 1024)) \
            "${TOPICS[@]}" < /dev/null
else
    ros2 bag record -o "$BAG_DIR" -s mcap \
        --max-cache-size 536870912 --max-bag-size $((4 * 1024 * 1024 * 1024)) \
        "${TOPICS[@]}" < /dev/null
fi
rc=$?
[ "$DURATION" != "0" ] && [ "$rc" -eq 124 ] && rc=0   # timeout 到点是正常结束
echo "录包结束: $BAG_DIR (退出码 $rc)"
du -sh "$BAG_DIR" 2>/dev/null
exit $rc
