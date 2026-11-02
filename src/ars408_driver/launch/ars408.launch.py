import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# EQM5 前/后 ARS408（Continental 官方解析器 pe_ars408_ros）一键启动：
#   SocketCAN 接收（ros2_socketcan）→ /sensing/radar/can_raw
#   → 前向实例（id_base 0x600）+ 后向实例（id_base 0x610，同总线分址）
# 依赖：sudo apt install ros-humble-ros2-socketcan

# 用 launch 文件自身位置定位同包 config（源码树与 install 树均成立）
_HERE = os.path.dirname(__file__)
_FRONT_CONFIG = os.path.join(_HERE, os.pardir, "config", "ars408_front.yaml")
_REAR_CONFIG = os.path.join(_HERE, os.pardir, "config", "ars408_rear.yaml")


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "can_interface",
                default_value="can1",
                description="毫米波所在 SocketCAN 口（PDF：can1；2026-10-22 实测确认）",
            ),
            DeclareLaunchArgument(
                "launch_receiver",
                default_value="true",
                description="false = 不起 ros2_socketcan 接收端（已有别的 can_raw 来源时）",
            ),
            DeclareLaunchArgument(
                "config",
                default_value=_FRONT_CONFIG,
                description="前向 ARS408 参数（id_base 0x600 / frame_id 等）",
            ),
            DeclareLaunchArgument(
                "rear_config",
                default_value=_REAR_CONFIG,
                description="后向 ARS408 参数（id_base 0x610）",
            ),
            DeclareLaunchArgument(
                "start_rear",
                default_value="true",
                description="false = 只启前向（后向未接线/未确认时）",
            ),
            Node(
                package="ros2_socketcan",
                executable="socket_can_receiver_node_exe",
                name="socket_can_receiver",
                output="screen",
                parameters=[
                    {
                        "interface": LaunchConfiguration("can_interface"),
                        "interval_sec": 0.01,
                    }
                ],
                remappings=[("~/from_can_bus", "/sensing/radar/can_raw")],
                condition=IfCondition(LaunchConfiguration("launch_receiver")),
            ),
            Node(
                package="pe_ars408_ros",
                executable="pe_ars408_node",
                name="ars408_front",
                output="screen",
                parameters=[LaunchConfiguration("config")],
                remappings=[
                    ("~/input/frame", "/sensing/radar/can_raw"),
                    ("~/output/objects", "/sensing/radar/front/objects"),
                    ("~/output/scan", "/sensing/radar/front/scan"),
                ],
            ),
            Node(
                package="pe_ars408_ros",
                executable="pe_ars408_node",
                name="ars408_rear",
                output="screen",
                parameters=[LaunchConfiguration("rear_config")],
                remappings=[
                    ("~/input/frame", "/sensing/radar/can_raw"),
                    ("~/output/objects", "/sensing/radar/rear/objects"),
                    ("~/output/scan", "/sensing/radar/rear/scan"),
                ],
                condition=IfCondition(LaunchConfiguration("start_rear")),
            ),
        ]
    )
