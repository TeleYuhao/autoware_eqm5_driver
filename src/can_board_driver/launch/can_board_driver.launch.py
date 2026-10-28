from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription(
        [
            # 0-自动驾驶(横+纵) 1-纵向标定(不控横向) 2-横向标定(不控纵向)
            # 默认 0 = 正常自动驾驶。标定时显式传：ros2 launch can_board_driver \
            #   can_board_driver.launch.py control_mode:=1
            DeclareLaunchArgument("control_mode", default_value="0"),
            # 只听不发：与原版驱动并跑对比时置 true，不向总线发送任何控制帧
            DeclareLaunchArgument("rx_only", default_value="false"),
            Node(
                package="can_board_driver",
                executable="can_board_driver_node",
                name="can_board_driver_node",
                output="screen",
                parameters=[
                    {
                        "cancom": "can0",
                        "control_mode": LaunchConfiguration("control_mode"),
                        "rx_only": ParameterValue(
                            LaunchConfiguration("rx_only"), value_type=bool
                        ),
                    }
                ],
            ),
        ]
    )
