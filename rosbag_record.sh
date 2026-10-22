#!/usr/bin/env bash
# =============================================================================
# EQM5 全传感器录包脚本
#
# 用法:
#   ./rosbag_record.sh                    # 录到 bags/eqm5_<时间戳>, Ctrl+C 停止
#   ./rosbag_record.sh /media/ssd/demo    # 指定输出目录
#   ./rosbag_record.sh auto 600           # 自动命名, 录 600 秒自动停止
#
# 录制内容(28 个话题):
#   4× 激光雷达 pointcloud_raw_ex(Autoware 预处理输入)
#   IMU(/sensing/imu/imu_data, twist) + GNSS(fix, heading_deg)
#   底盘 /actuator
#   毫米波 front/rear ×(sensorradar + radar_objects + radar_info)
#   7× 相机 image/compressed + 6× camera_info(camera_07 无内参)
#
# 磁盘占用参考(2026-10-22 实测带宽): 合计 ~230 MB/s ≈ 0.8 TB/小时
#   激光雷达 ~195 MB/s(4×49) | 相机 ~36 MB/s(7×5.1) | 其余可忽略
#
# 说明:
#   - mcap 存储(单文件, 车机已装插件), 512MB 写盘缓冲, 4GB 自动分片
#   - 回放: ros2 bag play <目录>;  mcap 也可用 PlotJuggler/Fox 直接打开
#   - QoS 自适应: rosbag2 按发布端 QoS 订阅, BEST_EFFORT/transient_local 均可录
# =============================================================================
set -u

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BAG_DIR="${1:-auto}"
DURATION="${2:-0}"   # 秒; 0 = 录到 Ctrl+C

if [ "$BAG_DIR" = "auto" ]; then
    BAG_DIR="$WS_DIR/bags/eqm5_$(date +%Y%m%d_%H%M%S)"
fi
mkdir -p "$(dirname "$BAG_DIR")"

# 磁盘余量预检
FREE_GB=$(df -BG --output=avail "$(dirname "$BAG_DIR")" | tail -1 | tr -dc '0-9')
if [ "$FREE_GB" -lt 100 ]; then
    echo "WARN: 目标磁盘仅剩 ${FREE_GB}GB, 全量录制约 0.8TB/小时, 请确认!"
fi

set +u
source /opt/ros/humble/setup.bash
source "$WS_DIR/install/setup.bash"
set -u
# 修复: 这两个纯消息包因 .catkin 布局未被 setup.bash 链入 AMENT_PREFIX_PATH,
# 缺了会导致录包器报 "unknown type" 而丢弃 /actuator 与 /sensing/radar/*/sensorradar
for p in common_msgs_humble radar_msgs_humble; do
    [ -d "$WS_DIR/install/$p" ] && export AMENT_PREFIX_PATH="$WS_DIR/install/$p:$AMENT_PREFIX_PATH"
done

TOPICS=(
    /sensing/lidar/front/pointcloud_raw_ex
    /sensing/lidar/rear/pointcloud_raw_ex
    /sensing/lidar/left/pointcloud_raw_ex
    /sensing/lidar/right/pointcloud_raw_ex
    /sensing/imu/imu_data
    /sensing/imu/twist
    /sensing/gnss/fix
    /sensing/gnss/heading_deg
    /actuator
    /sensing/radar/front/sensorradar
    /sensing/radar/front/radar_objects
    /sensing/radar/front/radar_info
    /sensing/radar/rear/sensorradar
    /sensing/radar/rear/radar_objects
    /sensing/radar/rear/radar_info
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

echo "输出: $BAG_DIR  (mcap, 4GB 分片)"
echo "话题: ${#TOPICS[@]} 个; Ctrl+C 优雅停止并 finalize"
[ "$DURATION" != "0" ] && echo "时长: ${DURATION}s 后自动停止"

if [ "$DURATION" != "0" ]; then
    timeout --signal=INT "$DURATION" \
        ros2 bag record -o "$BAG_DIR" -s mcap \
            --max-cache-size 512 --max-bag-size $((4 * 1024 * 1024 * 1024)) \
            "${TOPICS[@]}" < /dev/null
else
    ros2 bag record -o "$BAG_DIR" -s mcap \
        --max-cache-size 512 --max-bag-size $((4 * 1024 * 1024 * 1024)) \
        "${TOPICS[@]}" < /dev/null
fi
rc=$?
[ "$DURATION" != "0" ] && [ "$rc" -eq 124 ] && rc=0   # timeout 到点是正常结束
echo "录包结束: $BAG_DIR (退出码 $rc)"
du -sh "$BAG_DIR" 2>/dev/null
exit $rc
