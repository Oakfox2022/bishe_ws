#!/usr/bin/env python
# -*- encoding: utf-8 -*-
'''
@file          :navigation.launch.py
@Description   :自主导航仿真
@Date          :2025/04/27 16:37:57
@Autor         :Leo
@Version       :v1.0
'''

import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.actions import IncludeLaunchDescription, TimerAction

def launch_setup(context, *args, **kwargs):
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
    xacro_file = os.path.join(os.path.join(get_package_share_directory("leaper_urdf")), 'xacro', 'robot.xacro')
    robot_description = xacro.process_file(xacro_file).toxml()

    # 仿真系统时间
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation/Gazebo clock')

    # 延时启动RVIZ
    rviz_node = TimerAction(
        period=5.0,  # 延迟5秒启动
        actions=[
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz_ocs2',
                output='screen',
                arguments=['-d' + os.path.join(get_package_share_directory('leaper_navigation'), 'config', 'navigation.rviz')]
            )
        ]
    )

    # 启动Gazebo
    gazebo_client_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [PathJoinSubstitution([FindPackageShare("gazebo_ros"), "launch", "gazebo.launch.py"])]
        ),
        launch_arguments={'world': os.path.join(get_package_share_directory('leaper_gazebo'), 'world', 'roomMin.world'),"verbose": "false"}.items(),
    )

    gazebo_client_node = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'robot',
            '-topic', 'robot_description',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.5',
            '-Y', '0.0'
        ],
        parameters=[{'use_sim_time': True}]
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[
            {
                'use_sim_time': True,
                'publish_frequency': 20.0,
                'use_tf_static': True,
                'ignore_timestamp': True,
                'robot_description': robot_description,
            }],
    )

    joint_state_publisher = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster",
                   "--controller-manager", "/controller_manager"],
        parameters=[{'use_sim_time': True}]
    )

    imu_sensor_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["imu_sensor_broadcaster",
                   "--controller-manager", "/controller_manager"],
    )

    leg_pd_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["leg_pd_controller",
                   "--controller-manager", "/controller_manager"],
    )

    leaper_controller = Node(
        package="controller_manager",
        executable="spawner",
        output='screen',
        arguments=["leaper_controller", "--controller-manager", "/controller_manager"],
    )

    # 遥控手臂节点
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
        parameters=[{
		            'use_sim_time': True,
		            'simulation': True,
                    'odomEnable': True,
                    'twistEnable': True,}]
    )

    
    # 导航配置文件
    pkg_path = os.path.join(get_package_share_directory("leaper_navigation"))
    map_file = os.path.join(pkg_path, '../../../../src','leaper_navigation/maps')# 根据 install 路径推算 src 路径
    map_file = os.path.abspath(map_file)
    map_file = map_file + '/map.yaml'
    map_yaml = LaunchConfiguration('map',default=map_file)
    nav2_param_yaml = LaunchConfiguration('params_file',default=os.path.join(get_package_share_directory('leaper_navigation'),'params','nav2.yaml'))
    declare_map_yaml = DeclareLaunchArgument('map', default_value=map_yaml, description='map file')
    declare_param_yaml = DeclareLaunchArgument('params_file', default_value=nav2_param_yaml, description='param file')
    # 启动导航
    navigation_launch = TimerAction(
        period=8.0,  # 延迟5秒启动
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(get_package_share_directory('leaper_navigation'),'launch', 'track.launch.py')),
            ),
        ]
    )
    
    return [
        declare_use_sim_time,
        declare_map_yaml,
        declare_param_yaml,
        robot_state_publisher,
        gazebo_client_launch,
        TimerAction(period=2.0, actions=[leg_pd_controller]),
        TimerAction(period=3.0, actions=[gazebo_client_node]), 
        joystick_node,
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=leg_pd_controller, # 等待节点退出后再启动以下节点
                on_exit=[
                    imu_sensor_broadcaster, 
                    joint_state_publisher, 
                    leaper_controller,
                    leaper_control_node,
                    rviz_node,
                    navigation_launch
                    ], # 按顺序启动
            )
        ),
    ]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=launch_setup)])

