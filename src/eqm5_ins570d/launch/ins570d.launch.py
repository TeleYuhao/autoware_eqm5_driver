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

    return LaunchDescription(
        [
            DeclareLaunchArgument("serial_port", default_value="/dev/ttysWK1"),
            DeclareLaunchArgument("baudrate", default_value="115200"),
            DeclareLaunchArgument("frame_id", default_value="base_link"),
            DeclareLaunchArgument("publish_twist", default_value="true"),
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
