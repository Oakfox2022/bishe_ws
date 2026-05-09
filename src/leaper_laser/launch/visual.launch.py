#!/usr/bin/env python3
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    # RViZ2 settings
    rviz2_config = os.path.join(
        get_package_share_directory('leaper_laser'),
        'rviz2',
        'laser.rviz'
    )
  
    rviz2_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_show_stl27l',
        arguments=['-d',rviz2_config],
        output='screen'
    )

    base_link_to_laser_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_link_to_base_laser_stl27l',
        arguments=['0.26473','0','0.1303','-1.57079633','0','0','base_link','laser_link']
    )
    #Include LDLidar launch file
    ldlidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('leaper_laser'),
            '/launch/laser.launch.py'
        ])
    )

    # Define LaunchDescription variable
    ld = LaunchDescription()
    ld.add_action(base_link_to_laser_tf_node)
    ld.add_action(ldlidar_launch)
    ld.add_action(rviz2_node)
    
    return ld