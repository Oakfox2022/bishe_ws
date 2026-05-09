#!/usr/bin/env python
# -*- encoding: utf-8 -*-
'''
@file          :running.launch.py
@Description   :四足机器人基础操控
@Date          :2024/11/06 08:43:38
@Autor         :Leo
@Version       :v1.0
'''


import os
import xacro
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


package_description = "leaper_urdf"

def process_xacro():
    pkg_path = os.path.join(get_package_share_directory(package_description))
    xacro_file = os.path.join(pkg_path, 'xacro', 'robot.xacro')
    robot_description_config = xacro.process_file(xacro_file)
    return robot_description_config.toxml()

def generate_launch_description():
    rviz_config_file = os.path.join(get_package_share_directory(package_description), "config", "leaper.rviz")
    robot_description = process_xacro()


    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz_ocs2',
        output='screen',
        arguments=["-d", rviz_config_file]
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {
                'publish_frequency': 100.0,
                'use_tf_static': True,
                'robot_description': robot_description
            }
        ],
    )

    joint_state_publisher_gui = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher',
        output='screen',
    )

    # 启动控制节点
    running_node = Node(
        package="leaper_control",
        executable="running",
        output="screen",
    )

    return LaunchDescription([
        rviz_node,
        robot_state_publisher,
        joint_state_publisher_gui,
        running_node
    ])