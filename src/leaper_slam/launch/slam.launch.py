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
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.actions import TimerAction, ExecuteProcess
from launch.conditions import IfCondition

def generate_launch_description():

    xacro_file = os.path.join(os.path.join(get_package_share_directory("leaper_urdf")), 'xacro', 'robot.xacro')
    robot_description = xacro.process_file(xacro_file).toxml()
    
    # 是否启用 rosbag 录制
    declare_rosbag_record = DeclareLaunchArgument(
        'rosbag_record',
        default_value='false',
        description='Enable rosbag recording'
    )

    # slam_toolbox参数文件
    slam_params = os.path.join(
        get_package_share_directory('leaper_slam'),'config','toolbox_async.yaml'
    )

    # 是否启动键盘控制节点
    keyBoard = False

    # 条件启动 rosbag 录制
    rosbag_record = ExecuteProcess(
        cmd=[
            'ros2', 'bag', 'record',
            '/scan', '/tf', '/tf_static'
        ],
        output='screen',
        condition=IfCondition(LaunchConfiguration('rosbag_record'))
    )

    # 延时启动RVIZ
    declare_show_rviz = DeclareLaunchArgument('rviz', default_value='true')
    rviz_node = TimerAction(
        period=3.0,
        actions=[
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz_ocs2',
                output='screen',
                condition=IfCondition(LaunchConfiguration('rviz')),
                arguments=['-d' + os.path.join(get_package_share_directory('leaper_slam'), 'config', 'slam.rviz')]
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
                     'twistEnable': True,
                    'tfEnable': True,
                    'keyBoard': keyBoard,
                     }]
    )

    # 启动激光雷达
    ldlidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('leaper_laser'),
            '/launch/laser.launch.py'
        ])
    )

    # 启动slam_toolbox异步建图
    slam_toolbox = TimerAction(
        period=5.0,  # 延迟5秒启动
        actions=[
            Node(
                package='slam_toolbox',
                executable='async_slam_toolbox_node',
                name='slam_toolbox',
                output='screen',
                parameters=[slam_params,{'use_sim_time': False}]
            )
        ]
    )
    
    # slam_gmapping
    slam_gmapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('slam_gmapping'),
            'launch', 'slam_gmapping.launch.py')),
    )

    # ================= rf2o =================    
    rf2o_node = Node(
        package='rf2o_laser_odometry',
        executable='rf2o_laser_odometry_node2',
        name='rf2o_laser_odometry',
        output='screen',
        parameters=[{
                    'laser_scan_topic' : '/scan',
                    'odom_topic' : '/odom_rf2o',
                    'publish_tf' : True,
                    'base_frame_id' : 'base_link',
                    'odom_frame_id' : 'odom',
                    'init_pose_from_topic' : '',
                    'freq' : 10.0}],
    )

    rf2o_delayed = TimerAction(
        period=5.0,
        actions=[rf2o_node]
    )

    # ================= EKF =================
    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        parameters=[
            os.path.join(get_package_share_directory('leaper_slam'), 'config', 'ekf.yaml'),
            {'use_sim_time': False}
        ],
        output='screen'
    )

    ekf_delayed = TimerAction(
        period=6.0,
        actions=[ekf]
    )

    # ================= keyboardcontrol =================
    keyboardcontrol = ExecuteProcess(
        condition=IfCondition(
            PythonExpression([str(keyBoard)])
        ),

        cmd=[
            'gnome-terminal', '--',
            'bash', '-c',
            'ros2 run leaper_control keyboardcontrol; exec bash'
        ],
        additional_env=os.environ,
        output='screen'
    )

    return LaunchDescription([
        declare_rosbag_record,
        rosbag_record,
        declare_show_rviz,
        robot_state_publisher, 
        joystick_node,
        leaper_control_node,
        ldlidar_launch,
        rviz_node,
        rf2o_delayed,
        # ekf_delayed,
        # slam_toolbox,
        # slam_gmapping,
        keyboardcontrol
        ])

