#!/usr/bin/env python3
# -*- encoding: utf-8 -*-
'''
@file          :robot.launch.py
@Description   :四足机器人运动控制任务
@Date          :2024/12/12 15:09:01
@Autor         :Leo
@Version       :v1.0
'''
import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

def generate_launch_description():

    pkg_path = os.path.join(get_package_share_directory("leaper_urdf"))
    pkg_control_path = get_package_share_directory('leaper_control')
    xacro_file = os.path.join(pkg_path, 'xacro', 'robot.xacro')
    robot_description = xacro.process_file(xacro_file).toxml()

    # 启动Rviz
    declare_show_rviz = DeclareLaunchArgument('rviz', default_value='true')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz_ocs2',
        output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
        arguments=['-d' + os.path.join(pkg_control_path, 'config', 'control.rviz')]
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[
            {
                'publish_frequency': 20.0,
                'use_tf_static': True,
                'robot_description': robot_description,
                'ignore_timestamp': True
            }
        ],
    )

    # 遥控手柄节点
    joystick_node = Node(
        package='joy',
        executable='joy_node',
        name='joynode',
        parameters=[{'dev': '/dev/input/joystick'}] # 遥控手柄设备
    )

    # 启动四足机器人控制算法
    leaper_control_node = Node(
        package='leaper_control',
        executable='controller',
        output='screen',
        parameters=[{'simulation': False,
                     'odomEnable': False,
                     'twistEnable': False,}]
    )

    return LaunchDescription([
        declare_show_rviz,
        rviz_node, 
        robot_state_publisher, 
        joystick_node,
        leaper_control_node
        ])


