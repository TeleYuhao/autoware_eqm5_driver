from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # 0-自动驾驶(横+纵) 1-纵向标定(不控横向) 2-横向标定(不控纵向)
        # 默认 0 = 正常自动驾驶。标定时显式传：ros2 launch can_board_driver \
        #   can_board_driver.launch.py control_mode:=1
        DeclareLaunchArgument('control_mode', default_value='0'),
        Node(
            package='can_board_driver',
            executable='can_board_driver_node',
            name='can_board_driver_node',
            output='screen',
            parameters=[{
                'cancom': 'can0',
                'control_mode': LaunchConfiguration('control_mode'),
            }]
        )
    ])