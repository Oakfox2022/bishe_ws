#!/usr/bin/env python
# -*- encoding: utf-8 -*-
'''
@file          :slam.launch.py
@Description   :机器人SLAM建图
@Date          :2024/12/12 11:41:40
@Autor         :Leo
@Version       :v1.0
'''

import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.actions import TimerAction
from launch.conditions import IfCondition

def generate_launch_description():

    xacro_file = os.path.join(os.path.join(get_package_share_directory("leaper_urdf")), 'xacro', 'robot.xacro')
    robot_description = xacro.process_file(xacro_file).toxml()
    
    # 延时启动RVIZ
    declare_show_rviz = DeclareLaunchArgument('rviz', default_value='true')
    rviz_node = TimerAction(
        period=3.0,  # 延迟5秒启动
        actions=[
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz_ocs2',
                output='screen',
                condition=IfCondition(LaunchConfiguration('rviz')),
                arguments=['-d' + os.path.join(get_package_share_directory('leaper_navigation'), 'config', 'navigation.rviz')]
            )
        ]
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
                     'odomEnable': True,
                     'slamEnable': True, 
                     'twistEnable': True,}]
    )

    # 启动激光雷达
    ldlidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('leaper_laser'),
            '/launch/laser.launch.py'
        ])
    )

    # 二维激光SLAM
    slam_toolbox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('leaper_slam'),
            'launch', 'toolbox.launch.py')),
    )
    
    return LaunchDescription([
        declare_show_rviz,
        robot_state_publisher, 
        joystick_node,
        leaper_control_node,
        ldlidar_launch,
        rviz_node,
        slam_toolbox
        ])

