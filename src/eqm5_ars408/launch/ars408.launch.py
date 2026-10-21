import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 用 launch 文件自身位置定位同包 config（源码树与 install 树均成立）
_HERE = os.path.dirname(__file__)
_FRONT_CONFIG = os.path.join(_HERE, os.pardir, "config", "ars408_front.yaml")
_REAR_CONFIG = os.path.join(_HERE, os.pardir, "config", "srr308_rear.yaml")


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config",
                default_value=_FRONT_CONFIG,
                description="前向 ARS408 参数 yaml（interface / id_base）",
            ),
            DeclareLaunchArgument(
                "rear_config",
                default_value=_REAR_CONFIG,
                description="后向 SRR308 参数 yaml",
            ),
            DeclareLaunchArgument(
                "start_rear",
                default_value="true",
                description="false = 只启前向（后 308 未接线/未确认时）",
            ),
            Node(
                package="eqm5_ars408",
                executable="ars408_node",
                name="ars408_front",
                output="screen",
                parameters=[LaunchConfiguration("config")],
                remappings=[
                    ("~/sensorradar", "/sensing/radar/front/sensorradar"),
                    ("~/radar_objects", "/sensing/radar/front/radar_objects"),
                    ("~/radar_info", "/sensing/radar/front/radar_info"),
                ],
            ),
            Node(
                package="eqm5_ars408",
                executable="ars408_node",
                name="srr308_rear",
                output="screen",
                parameters=[LaunchConfiguration("rear_config")],
                remappings=[
                    ("~/sensorradar", "/sensing/radar/rear/sensorradar"),
                    ("~/radar_objects", "/sensing/radar/rear/radar_objects"),
                    ("~/radar_info", "/sensing/radar/rear/radar_info"),
                ],
                condition=IfCondition(LaunchConfiguration("start_rear")),
            ),
        ]
    )
