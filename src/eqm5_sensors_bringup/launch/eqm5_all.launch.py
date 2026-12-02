#!/usr/bin/env python3
"""
EQM5 全传感器一键启动（start_all_sensors.sh 的 ros2 launch 替代，见 ADR-0001）。

编排与旧脚本一致（2026-11-11 起 radar/can 默认不启，见各自参数说明）：
  1. INS 最先启动（默认不下发步进，sync_host_clock:=false；授时归 v2 硬链 chrony），
     输出 tee 到 ins_log 供授时门监看；
  2. 授时门（timesync_gate.sh）等待授时收敛放行（v1 δ 收敛判据不依赖步进行，
     TIMESYNC_GATE_SOURCE=chrony 可切票 08 判据），超时告警放行不阻塞出车；
  3. 门放行后启动 camera / lidar（radar/can 需显式 :=true），其余传感器不跨时钟步进。

两条特殊用法（语义不同，不得混用）：
  - 数据链可用性模式（跳过门直接放行，不步进）：
    ros2 launch eqm5_sensors_bringup eqm5_all.launch.py ins_sync_host_clock:=false gate_timeout_s:=0
  - 应急恢复步进（保门；先停已在跑的传感器/栈，INS 先步进、门放行后再起传感器）：
    ros2 launch eqm5_sensors_bringup eqm5_all.launch.py ins_sync_host_clock:=true

与同包 sensors_all.launch.xml 的分工（防双入口漂移）：
  - 本文件 = 完整外场编排（start_all_sensors.sh 等价）：含相机 + 底盘 CAN；
  - sensors_all.launch.xml = 传感采集/录包场景：不含相机/CAN/授时门，且
    与 Autoware 栈互斥（栈内 launch_sensing_driver 已自带 LiDAR 驱动，勿双开）。

CAN 安全提示（承接旧脚本口径）：can_board_driver 自身 rx_only 默认 false，
节点启动即"愿意自动"，实车必须有安全员在位（见 AGENTS.md ⚠️安全节）；
M3 授权流程请走 vehicle_interface.launch.xml，勿只靠本编排。

前置条件：
  - 已 source /opt/ros/humble/setup.bash 与工作空间 install/setup.bash；
  - can0 已配置 UP（500kbit/s，sudo ip link ...——旧脚本代做的 sudo 拉起不再有）；
  - 相机设备权限已用 src/eqm5_camera/scripts/setup_env.sh 装好。
日志：组件输出进 launch 统一日志（~/.ros/log），INS 另有 ins_log 一份；
vehicle_interface 不在此编排（Autoware 侧权威入口 eqm5_vehicle_launch，见 AGENTS.md）。
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def _include(pkg, launch_file, arguments=None, condition=None):
    # AnyLaunchDescriptionSource：按目标文件后缀自动分发前端（XML/py/yaml）。
    # 此前用 PythonLaunchDescriptionSource 把 .xml 当 Python 源码解析——
    # SyntaxError: invalid character '（' (U+FF08)，2026-11-10 实车首跑实证
    return IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare(pkg), 'launch', launch_file])),
        launch_arguments=(arguments or {}).items(),
        condition=condition,
    )


def generate_launch_description():
    try:
        gate_script = os.path.join(
            get_package_share_directory('eqm5_ins570d'), 'tools', 'timesync_gate.sh')
    except PackageNotFoundError:
        gate_script = 'timesync_gate.sh'  # 占位：包未装时描述仍可生成，执行到门会报找不到命令

    declarations = [
        DeclareLaunchArgument('ins_port', default_value='/dev/ttysWK1'),
        DeclareLaunchArgument('ins_baud', default_value='115200'),
        DeclareLaunchArgument('ins_sync_host_clock', default_value='false',
                              description='false=不下发步进（ADR-0004 第 4 条，chrony 为系统钟唯一调节者）；'
                                          'true=应急手动步进（保门；先停其余传感器防跨步进，驱动仓票 10）'),
        DeclareLaunchArgument('gate_timeout_s', default_value='60',
                              description='授时门超时秒数（0=立即放行，等效旧 TIMESYNC_GATE=skip）'),
        DeclareLaunchArgument('gate_threshold_ms', default_value='200'),
        DeclareLaunchArgument('ins_log', default_value='/tmp/eqm5_ins.log',
                              description='INS 输出 tee 目标，授时门监看此文件'),
        DeclareLaunchArgument('camera_mask', default_value='223'),
        DeclareLaunchArgument('camera_fps_cap', default_value='10'),
        DeclareLaunchArgument('camera_format', default_value='jpeg'),
        DeclareLaunchArgument('can_mode', default_value='0',
                              description='底盘模式：0 自动驾驶 / 1 纵向标定 / 2 横向标定'),
        # 2026-11-11 实证: lidar 感知模式下 /sensing/radar/* 订阅者恒 0,
        # 三件套(socket_can_receiver + 2x ars408) ≈ 27% CPU 纯死重;
        # 切 lidar_radar_fusion 时 radar:=true 开回
        DeclareLaunchArgument('radar', default_value='false',
                              description='毫米波链(默认 false,无人消费)'),
        # 2026-11-11 实证: 与 Autoware 栈(launch_vehicle_interface:=true)同开
        # 会双开 can_board_driver;栈在跑时保持 false,由栈 vehicle 层负责
        DeclareLaunchArgument('can', default_value='false',
                              description='底盘 CAN(默认 false;栈在跑时勿开)'),
    ]

    # INS 经 bash | tee 落一份稳定路径日志：授时门按文件监看步进/收敛行（旧 sensor_logs/ins.log 的等价物）
    ins = ExecuteProcess(
        cmd=['bash', '-lc',
             ['ros2 launch eqm5_ins570d ins570d.launch.py'
              ' serial_port:=', LaunchConfiguration('ins_port'),
              ' baudrate:=', LaunchConfiguration('ins_baud'),
              ' sync_host_clock:=', LaunchConfiguration('ins_sync_host_clock'),
              ' 2>&1 | tee ', LaunchConfiguration('ins_log')]],
        output='screen',
    )

    gate = ExecuteProcess(
        cmd=[gate_script,
             LaunchConfiguration('ins_log'),
             LaunchConfiguration('gate_timeout_s'),
             LaunchConfiguration('gate_threshold_ms')],
        output='screen',
    )

    sensors = [
        _include('eqm5_camera', 'camera.launch.py', {
            'mask': LaunchConfiguration('camera_mask'),
            'fps_cap': LaunchConfiguration('camera_fps_cap'),
            'format': LaunchConfiguration('camera_format'),
            'wait_gate': 'false',  # 门已在本层等过，组件直接起
        }),
        _include('nebula_vanjee', 'vanjee_eqm5_all.launch.xml'),
        _include('pe_ars408_ros', 'ars408.launch.py',
                 condition=IfCondition(LaunchConfiguration('radar'))),
        _include('can_board_driver', 'can_board_driver.launch.py', {
            'control_mode': LaunchConfiguration('can_mode'),
        }, condition=IfCondition(LaunchConfiguration('can'))),
    ]

    return LaunchDescription(
        declarations +
        [ins, gate, RegisterEventHandler(OnProcessExit(target_action=gate, on_exit=sensors))]
    )
