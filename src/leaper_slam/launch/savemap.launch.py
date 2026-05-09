#!/usr/bin/env python
# -*- encoding: utf-8 -*-
'''
@file          :save_toolbox.launch.py
@Description   :保存Slam_toolbox建图数据
@Date          :2025/01/08 21:22:50
@Autor         :Leo
@Version       :v1.0
'''

import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_path = os.path.join(get_package_share_directory("leaper_navigation"))
    map_file = os.path.join(pkg_path, '../../../../src','leaper_navigation/maps')# 根据 install 路径推算 src 路径
    map_file = os.path.abspath(map_file)

    if os.path.exists(map_file):
        print(f"Save SLAM-ToolBox map data: {map_file}")
    else:
        print(f"[ERROR] Failed to find Path : {map_file}")
    
    map_file = map_file + '/map'
    
    # 保存建图原始数据文件
    cmd = ['ros2 service', 'call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph ', '"{filename: ', map_file,'}"']  # 示例命令
    save_data_cmd = ExecuteProcess(
        cmd=cmd,
        output='screen',  
        shell=True         # 如果需要在 shell 中运行
    )

    # 保存地图文件
    cmd = ['ros2 run', 'nav2_map_server map_saver_cli -f', map_file]  # 示例命令
    save_map_cmd = ExecuteProcess(
        cmd=cmd,
        output='screen' ,  
        shell=True         # 如果需要在 shell 中运行
    )
    
    # 创建 LaunchDescription
    return LaunchDescription([
        save_data_cmd,
        save_map_cmd
    ])
