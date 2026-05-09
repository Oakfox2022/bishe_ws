#!/usr/bin/env python
# -*- encoding: utf-8 -*-
'''
@file          :slam_toolbox.launch.py
@Description   :
@Date          :2025/01/06 13:51:33
@Autor         :Leo
@Version       :v1.0
'''

import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.actions import TimerAction

def generate_launch_description():
    
    # slam_toolbox参数文件
    slam_params = os.path.join(
        get_package_share_directory('leaper_slam'),'config','toolbox_async.yaml'
    )

    # 启动slam_toolbox异步建图
    async_slam_toolbox = TimerAction(
        period=5.0,  # 延迟5秒启动
        actions=[
            Node(
                package='slam_toolbox',
                executable='async_slam_toolbox_node',
                name='slam_toolbox',
                output='screen',
                parameters=[slam_params,{'use_sim_time': True}] # 仿真系统时间
            )
        ]
    )

    return LaunchDescription([
        async_slam_toolbox
        ])

