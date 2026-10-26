# Copyright 2026 EQM5 项目
#
# eqm5_ins570d 启动文件。
#
# 波特率说明（README「波特率矛盾」一节）：本车大概率 63B@150Hz@115200，
# 但 eqm5 既有 Novatel 参考链路按 230400 部署。两个波特率均可配：
#   ros2 launch eqm5_ins570d ins570d.launch.py                      # 115200（默认）
#   ros2 launch eqm5_ins570d ins570d.launch.py baudrate:=230400     # 230400

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    serial_port = LaunchConfiguration("serial_port")
    baudrate = LaunchConfiguration("baudrate")
    frame_id = LaunchConfiguration("frame_id")
    publish_twist = LaunchConfiguration("publish_twist")
    use_gps_time = LaunchConfiguration("use_gps_time")
    sync_host_clock = LaunchConfiguration("sync_host_clock")
    sync_step_threshold_ms = LaunchConfiguration("sync_step_threshold_ms")

    return LaunchDescription(
        [
            DeclareLaunchArgument("serial_port", default_value="/dev/ttysWK1"),
            DeclareLaunchArgument("baudrate", default_value="115200"),
            DeclareLaunchArgument("frame_id", default_value="base_link"),
            DeclareLaunchArgument("publish_twist", default_value="true"),
            # header.stamp 用帧内 GPS 时间（默认开）；关闭则退回主机时间
            DeclareLaunchArgument("use_gps_time", default_value="true"),
            # 授时：用 GPS 时间步进校主机钟（需 root；首次步进建议在其他
            # 传感器启动前完成，见 docs/ins570d-授时与时基统一方案.md）
            DeclareLaunchArgument("sync_host_clock", default_value="false"),
            # 步进阈值 ms：|主机-GPS| 超过才步进（默认 200，见授时文档 §3）
            DeclareLaunchArgument("sync_step_threshold_ms", default_value="200"),
            Node(
                package="eqm5_ins570d",
                executable="ins570d_node",
                name="ins570d",
                namespace="ins570d",  # 裸话题名落在 /ins570d/* 下；remap 仍可覆盖为绝对名
                output="screen",
                parameters=[
                    {
                        "serial_port": serial_port,
                        "baudrate": ParameterValue(baudrate, value_type=int),
                        "frame_id": frame_id,
                        "publish_twist": ParameterValue(publish_twist, value_type=bool),
                        "use_gps_time": ParameterValue(use_gps_time, value_type=bool),
                        "sync_host_clock": ParameterValue(
                            sync_host_clock, value_type=bool
                        ),
                        "sync_step_threshold_ms": ParameterValue(
                            sync_step_threshold_ms, value_type=int
                        ),
                    }
                ],
                remappings=[
                    # 车端标准话题名（与 eqm5_sensor_kit_launch 的 imu/gnss 链对齐）
                    ("imu_data", "/sensing/imu/imu_data"),
                    ("gnss_fix", "/sensing/gnss/fix"),
                    ("twist", "/sensing/imu/twist"),
                ],
            ),
        ]
    )
