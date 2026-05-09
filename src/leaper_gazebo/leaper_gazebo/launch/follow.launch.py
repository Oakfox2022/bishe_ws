#!/usr/bin/env python3
# -*- encoding: utf-8 -*-
'''
@file          :gazebo.launch.py
@Description   :启动Gazebo仿真环境
@Date          :2024/12/12 15:09:01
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
from launch.actions import TimerAction

def launch_setup(context, *args, **kwargs):

    pkg_path = os.path.join(get_package_share_directory("leaper_urdf"))
    pkg_gazebo_path = get_package_share_directory('leaper_gazebo')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
    xacro_file = os.path.join(pkg_path, 'xacro', 'robot.xacro')
    robot_description = xacro.process_file(xacro_file).toxml()

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz_ocs2',
        output='screen',
        arguments=['-d' + os.path.join(pkg_gazebo_path, 'rviz', 'follow.rviz')]
    )
    
    gazebo_client_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [PathJoinSubstitution([FindPackageShare("gazebo_ros"), "launch", "gazebo.launch.py"])]
        ),
        launch_arguments={'world': os.path.join(pkg_gazebo_path, 'world', 'follow.world'),"verbose": "false"}.items(),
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

    joint_state_publisher = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster",
                   "--controller-manager", "/controller_manager"],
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
                    'odomEnable': False,
                    'twistEnable': True,}]
    )

    # 启动人像跟随
    follow_node = Node(
        package='leaper_vision',
        executable='follow',
        output='screen',
        parameters=[{
                    'use_sim_time': True,
                    'simulation': True, # 是否使用仿真环境
                    'showEnable': True, # 是否显示图像
                     }]
    )

    return [
        robot_state_publisher,
        gazebo_client_launch,
        TimerAction(period=2.0, actions=[leg_pd_controller]),
        TimerAction(period=3.0, actions=[gazebo_client_node]), 
        joystick_node,
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=leg_pd_controller, # 等待节点退出后再启动以下节点
                on_exit=[
                    rviz_node,
                    imu_sensor_broadcaster, 
                    joint_state_publisher, 
                    leaper_controller,
                    leaper_control_node,
                    follow_node
                    ], # 按顺序启动
            )
        ),
    ]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=launch_setup)])

