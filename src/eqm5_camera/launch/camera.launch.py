#!/usr/bin/env python3
"""
EQM5 7 路 GMSL 相机启动（替代旧命令 ./tztek_camera.sh ros2 223 10 [raw]）。

  ros2 launch eqm5_camera camera.launch.py                 # 缺省 = 7 路 jpeg 10fps（现网等价）
  ros2 launch eqm5_camera camera.launch.py format:=raw     # raw rgb8 直喂
  ros2 launch eqm5_camera camera.launch.py mask:=15        # 只启用 0~3 号相机

wait_gate:=true 时先跑授时门（eqm5_ins570d 的 timesync_gate.sh，监看 ins_log 指向的
INS 日志），放行后再起相机；gate_timeout_s:=0 等效立即放行（原 TIMESYNC_GATE=skip）。
SDK 库解析：LD_LIBRARY_PATH 注入包内 sdk/lib（含 sensorlib 与按 /proc/version 选定的
codec 版本），不依赖 /usr/lib；设备权限请先跑一次 scripts/setup_env.sh。
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _sdk_ld_library_path():
    """包内 SDK 库目录（顶层 + sensorlib + 按 /proc/version 选定的 codec 版本）。"""
    lib = os.path.join(get_package_share_directory('eqm5_camera'), 'sdk', 'lib')
    paths = [lib, os.path.join(lib, 'sensorlib')]
    try:
        with open('/proc/version', 'r') as f:
            version = f.read()
    except OSError:
        version = ''
    codec = 'jp5' if 'jp5' in version else 'jp6'
    paths.append(os.path.join(lib, 'codec_so', codec))
    parent = os.environ.get('LD_LIBRARY_PATH', '')
    return ':'.join(paths) + ((':' + parent) if parent else '')


def _make_camera_node(**kwargs):
    return Node(
        package='eqm5_camera',
        executable='tztek_camera_node',
        name='tztek_camera_node',
        output='screen',
        additional_env={'LD_LIBRARY_PATH': _sdk_ld_library_path()},
        parameters=[{
            'mask': ParameterValue(LaunchConfiguration('mask'), value_type=int),
            'fps_cap': ParameterValue(LaunchConfiguration('fps_cap'), value_type=int),
            'format': LaunchConfiguration('format'),
            'stamp_offset_ns': ParameterValue(
                LaunchConfiguration('stamp_offset_ns'), value_type=int),
            'qos_reliable': ParameterValue(LaunchConfiguration('qos_reliable'), value_type=bool),
            'qos_depth': ParameterValue(LaunchConfiguration('qos_depth'), value_type=int),
            'config_path': LaunchConfiguration('config_path'),
        }],
        **kwargs
    )


def generate_launch_description():
    # 授时门脚本来自 eqm5_ins570d；包未装（如 x64 开发机）时给占位路径，
    # 不让 launch 描述生成直接崩（wait_gate 未启用时不会执行到它）
    try:
        gate_script = os.path.join(
            get_package_share_directory('eqm5_ins570d'), 'tools', 'timesync_gate.sh')
    except PackageNotFoundError:
        gate_script = 'timesync_gate.sh'
    # SDK RT 线程降级守卫(2026-11-11): libgeccam 内部 20+ SCHED_RR 90 线程
    # 实车实证饿死整机普通调度,守卫每 2s 把进程内 RR/FIFO 线程降为 SCHED_OTHER
    rt_watchdog = os.path.join(
        get_package_share_directory('eqm5_camera'), 'scripts', 'rt_demote_watchdog.sh')

    declarations = [
        DeclareLaunchArgument('mask', default_value='223',
                              description='相机掩码（2^pipeid 之和；223=全部7路，<=0 回退 0..3）'),
        DeclareLaunchArgument('fps_cap', default_value='10',
                              description='发布帧率上限 fps（<=0 不限流，采集帧率不变）'),
        DeclareLaunchArgument('format', default_value='jpeg',
                              description='发布格式：jpeg（缺省，录包）| raw（rgb8 直喂感知）'),
        DeclareLaunchArgument('stamp_offset_ns', default_value='0',
                              description='时间戳补偿 ns（0 时回退环境变量 CAMERA_STAMP_OFFSET_NS）'),
        DeclareLaunchArgument('qos_reliable', default_value='true',
                              description='发布 QoS：true=reliable（现网口径），false=best_effort'),
        DeclareLaunchArgument('qos_depth', default_value='2', description='发布 QoS 队列深度'),
        DeclareLaunchArgument('wait_gate', default_value='false',
                              description='true=先跑授时门（监看 ins_log），放行后再起相机'),
        DeclareLaunchArgument('gate_log', default_value='/tmp/eqm5_ins.log',
                              description='授时门监看的 INS 日志（bringup 会 tee 到此路径）'),
        DeclareLaunchArgument('gate_timeout_s', default_value='60',
                              description='授时门超时秒数（0 = 立即放行，等效旧 TIMESYNC_GATE=skip）'),
        DeclareLaunchArgument('gate_threshold_ms', default_value='200',
                              description='授时门收敛阈值 ms（与 INS sync_step_threshold_ms 对齐）'),
        DeclareLaunchArgument('rt_watchdog', default_value='true',
                              description='SDK RT 线程降级守卫(libgeccam 的 RR90 线程会饿死整机调度,'
                                          '见 scripts/rt_demote_watchdog.sh 头注);设 EQM5_CAMERA_RT_PRIO 时守卫自动退避'),
        DeclareLaunchArgument('config_path', default_value='',
                              description='设备配置 json 路径（空=包内缺省 hb_j5dev.json 硬件触发）。'
                                          '台架/无 CPLD 场景用 hb_j5dev_freerun.json（trigger_mode=0）：'
                                          'trigger_mode=1 时 SDK 驱动 PWM 触发输出会电气干扰 INS 串口链路'
                                          '（见 .scratch/ins-link-degradation/issues/01）'),
    ]

    gate = ExecuteProcess(
        cmd=[gate_script,
             LaunchConfiguration('gate_log'),
             LaunchConfiguration('gate_timeout_s'),
             LaunchConfiguration('gate_threshold_ms')],
        output='screen',
        condition=IfCondition(LaunchConfiguration('wait_gate')),
    )

    watchdog = ExecuteProcess(
        cmd=[rt_watchdog],
        output='screen',
        condition=IfCondition(LaunchConfiguration('rt_watchdog')),
    )

    # wait_gate=false：直接起；wait_gate=true：授时门进程退出（放行/超时）后起
    node_direct = _make_camera_node(condition=UnlessCondition(LaunchConfiguration('wait_gate')))
    node_after_gate = _make_camera_node()

    return LaunchDescription(
        declarations +
        [gate, watchdog, node_direct,
         RegisterEventHandler(OnProcessExit(target_action=gate, on_exit=[node_after_gate]))]
    )
