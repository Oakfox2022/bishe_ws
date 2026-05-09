#!/usr/bin/env python3
# -*- encoding: utf-8 -*-
'''
@file          :explore.launch.py
@Description   :自主探索
@Date          :2025/06/18 09:37:15
@Autor         :HC
@Version       :v1.0
'''

import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription,TimerAction,OpaqueFunction,RegisterEventHandler
from launch_ros.actions import Node
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def launch_setup(context, *args, **kwargs):

    # 加载仿真模型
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
                arguments=['-d' + os.path.join(get_package_share_directory('leaper_explore'), 'rviz', 'explore.rviz')]
            )
        ]
    )
    
    # 启动Gazebo
    gazebo_client_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [PathJoinSubstitution([FindPackageShare("gazebo_ros"), "launch", "gazebo.launch.py"])]
        ),
        launch_arguments={'world': os.path.join(get_package_share_directory('leaper_gazebo'), 'world', 'roomMid.world'),"verbose": "false"}.items(),
    )

    # 设置机器人初始位置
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

    # 机器人状态发布器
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

    # 关节发布器
    joint_state_publisher = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster",
                   "--controller-manager", "/controller_manager"],
        parameters=[{'use_sim_time': True}]
    )

    # 陀螺仪数据
    imu_sensor_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["imu_sensor_broadcaster",
                   "--controller-manager", "/controller_manager"],
    )

    # pd微分控制器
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

    # 导航配置文件
    pkg_navi_path = get_package_share_directory('leaper_navigation')
    pkg_explore_path = get_package_share_directory('leaper_explore')
    pkg_path = os.path.join(pkg_navi_path)
    map_file = os.path.join(pkg_path, '../../../../src','leaper_navigation/maps')# 根据 install 路径推算 src 路径
    map_file = os.path.abspath(map_file)
    map_file = map_file + '/map.yaml'
    map_yaml = LaunchConfiguration('map',default=map_file)
    nav2_param_yaml = LaunchConfiguration('params_file',default=os.path.join(pkg_explore_path,'params','nav2.yaml'))
    declare_map_yaml = DeclareLaunchArgument('map', default_value=map_yaml, description='map file')
    declare_param_yaml = DeclareLaunchArgument('params_file', default_value=nav2_param_yaml, description='param file')

    # 启动导航
    navigation_launch = TimerAction(
        period=8.0,  # 延迟5秒启动
        actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(get_package_share_directory('nav2_bringup'), 'launch'), '/bringup_launch.py']),
        launch_arguments={
            'map': map_yaml,
            'use_sim_time': use_sim_time,
            'params_file': nav2_param_yaml}.items(),
        )
        ]
    )
    
    # 前沿搜索算法（explore_lite）
    explore_node = Node(
        package="leaper_explore",
        name="explore_node",
        executable="explore",
        output="screen",
        parameters=[os.path.join(get_package_share_directory("leaper_explore"), "params", "params.yaml"), 
                    {'use_sim_time': use_sim_time}],
        remappings = [("/tf", "tf"), ("/tf_static", "tf_static")],
    )

    return [
        declare_map_yaml,
        declare_param_yaml,
        gazebo_client_launch,
        TimerAction(period=2.0, actions=[leg_pd_controller]),
        TimerAction(period=3.0, actions=[gazebo_client_node]), 
        declare_use_sim_time,
        robot_state_publisher, 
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
                    async_slam_toolbox,
                    navigation_launch,
                    TimerAction(period=2.0, actions=[explore_node]),
                    ], # 按顺序启动
            )
        )
        ]

def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=launch_setup)])
