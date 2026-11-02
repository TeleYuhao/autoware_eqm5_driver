import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch.event_handlers import OnProcessStart
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
import lifecycle_msgs.msg

# EQM5 前/后 ARS408（Continental 官方解析器 pe_ars408_ros）一键启动：
#   SocketCAN 接收（ros2_socketcan）→ /sensing/radar/can_raw
#   → 前向实例（id_base 0x600）+ 后向实例（id_base 0x610，同总线分址）
# 依赖：sudo apt install ros-humble-ros2-socketcan
#
# 2026-11-02 X1 实测修复两处:
#   1) 接收端 remap 键 "~/from_can_bus" → "from_can_bus": ros2_socketcan 的
#      lifecycle 接收器以相对名发布 /from_can_bus,"~" 规则匹配不上,
#      解析器在 /sensing/radar/can_raw 空等;
#   2) socket_can_receiver 是 lifecycle 节点,launch 未编排配置/激活,
#      永远停在 unconfigured 不发布——补 OnProcessStart(CONFIGURE) →
#      OnStateTransition(configured)(ACTIVATE) 自动激活链。

# 用 launch 文件自身位置定位同包 config（源码树与 install 树均成立）
_HERE = os.path.dirname(__file__)
_FRONT_CONFIG = os.path.join(_HERE, os.pardir, "config", "ars408_front.yaml")
_REAR_CONFIG = os.path.join(_HERE, os.pardir, "config", "ars408_rear.yaml")


def generate_launch_description():
    # lifecycle 接收端: 必须用 LifecycleNode action(普通 Node 不携带生命周期信息),
    # 且需先定义引用再进 LaunchDescription(激活事件以它为目标)
    socket_can_receiver = LifecycleNode(
        package="ros2_socketcan",
        executable="socket_can_receiver_node_exe",
        name="socket_can_receiver",
        namespace="/",
        output="screen",
        parameters=[
            {
                "interface": LaunchConfiguration("can_interface"),
                "interval_sec": 0.01,
            }
        ],
        remappings=[("from_can_bus", "/sensing/radar/can_raw")],
        condition=IfCondition(LaunchConfiguration("launch_receiver")),
    )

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
            socket_can_receiver,
            # lifecycle 自动激活链: 进程启动后 CONFIGURE,configured 后 ACTIVATE
            RegisterEventHandler(
                OnProcessStart(
                    target_action=socket_can_receiver,
                    on_start=[
                        EmitEvent(
                            event=ChangeState(
                                lifecycle_node_matcher=matches_action(socket_can_receiver),
                                transition_id=lifecycle_msgs.msg.Transition.TRANSITION_CONFIGURE,
                            )
                        )
                    ],
                )
            ),
            RegisterEventHandler(
                OnStateTransition(
                    target_lifecycle_node=socket_can_receiver,
                    goal_state="inactive",
                    entities=[
                        EmitEvent(
                            event=ChangeState(
                                lifecycle_node_matcher=matches_action(socket_can_receiver),
                                transition_id=lifecycle_msgs.msg.Transition.TRANSITION_ACTIVATE,
                            )
                        )
                    ],
                )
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
