#!/usr/bin/env python3
"""
EQM5 全传感器一键启动 · rgb8 相机变体（编排复用 eqm5_all.launch.py，薄壳转发）。

与 eqm5_all.launch.py 的差异仅两点：
  1. 相机定死 format:=raw —— 节点走 raw 链发布 <base>/image_raw（rgb8 直喂感知），
     不再出 compressed（需要 jpeg 录包请用 eqm5_all.launch.py）；
  2. radar 与 can 默认均 true（本变体语义=全部传感器挂起，含毫米波与底盘 CAN）。
     ⚠️ 两条既有约束仍在：can_board_driver 节点启动即"愿意自动"，上位机一发布
     有效指令就会发真实控制帧，实车必须有安全员随时接管（AGENTS.md ⚠️安全节）；
     与 Autoware 栈（launch_vehicle_interface:=true）同跑时勿双开——栈的 vehicle
     层已自带 can_board_driver，此时应 can:=false 让栈负责（2026-11-11 实证）。

用法（其余编排细节——INS 先启→授时门→camera/lidar——与 eqm5_all 一致）：
  ros2 launch eqm5_sensors_bringup eqm5_all_rgb8.launch.py
  # 数据链可用性模式：跳过门直接放行（不步进；翻默认后与默认唯一差异就是跳门）：
  ros2 launch eqm5_sensors_bringup eqm5_all_rgb8.launch.py ins_sync_host_clock:=false gate_timeout_s:=0
  # 应急恢复步进（保门；先停已在跑的传感器/栈，INS 先步进、门放行后再起传感器）：
  ros2 launch eqm5_sensors_bringup eqm5_all_rgb8.launch.py ins_sync_host_clock:=true
  ros2 launch eqm5_sensors_bringup eqm5_all_rgb8.launch.py can:=false  # 栈在跑时（避免双开）

前置条件同 eqm5_all（source 两层 setup、can0 UP、setup_env.sh 已装设备权限）。
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # 转发面 = eqm5_all 的全部参数，唯独不含 camera_format（本变体定死 raw）
    forwarded = [
        DeclareLaunchArgument('ins_port', default_value='/dev/ttysWK1'),
        DeclareLaunchArgument('ins_baud', default_value='115200'),
        DeclareLaunchArgument('ins_sync_host_clock', default_value='false',
                              description='false=不下发步进（ADR-0004 第 4 条，chrony 为系统钟唯一调节者）；'
                                          'true=应急手动步进（保门；先停其余传感器防跨步进，驱动仓票 10）'),
        DeclareLaunchArgument('gate_timeout_s', default_value='60',
                              description='授时门超时秒数（0=立即放行）'),
        DeclareLaunchArgument('gate_threshold_ms', default_value='200'),
        DeclareLaunchArgument('ins_log', default_value='/tmp/eqm5_ins.log'),
        DeclareLaunchArgument('camera_mask', default_value='223'),
        DeclareLaunchArgument('camera_fps_cap', default_value='10'),
        DeclareLaunchArgument('can_mode', default_value='0',
                              description='底盘模式：0 自动驾驶 / 1 纵向标定 / 2 横向标定'),
        DeclareLaunchArgument('radar', default_value='true',
                              description='毫米波链（本变体默认 true=全传感器）'),
        DeclareLaunchArgument('can', default_value='true',
                              description='底盘 CAN（本变体默认 true=全传感器挂起；'
                                          '栈在跑时勿开会双开 can_board_driver；实车需安全员）'),
    ]

    all_sensors = IncludeLaunchDescription(
        # AnyLaunchDescriptionSource：按目标文件后缀自动分发前端（与 eqm5_all 同款惯例）
        AnyLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('eqm5_sensors_bringup'),
                                  'launch', 'eqm5_all.launch.py'])),
        launch_arguments={
            'ins_port': LaunchConfiguration('ins_port'),
            'ins_baud': LaunchConfiguration('ins_baud'),
            'ins_sync_host_clock': LaunchConfiguration('ins_sync_host_clock'),
            'gate_timeout_s': LaunchConfiguration('gate_timeout_s'),
            'gate_threshold_ms': LaunchConfiguration('gate_threshold_ms'),
            'ins_log': LaunchConfiguration('ins_log'),
            'camera_mask': LaunchConfiguration('camera_mask'),
            'camera_fps_cap': LaunchConfiguration('camera_fps_cap'),
            'camera_format': 'raw',  # rgb8 直喂（image_raw），本变体唯一硬差异
            'can_mode': LaunchConfiguration('can_mode'),
            'radar': LaunchConfiguration('radar'),
            'can': LaunchConfiguration('can'),
        }.items(),
    )

    return LaunchDescription(forwarded + [all_sensors])
