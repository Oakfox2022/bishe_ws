#!/usr/bin/env python
# -*- encoding: utf-8 -*-
'''
@file          :slam.launch.py
@Description   :SLAM建图仿真(遥控)
@Date          :2024/12/12 11:41:40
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
from launch.actions import TimerAction, ExecuteProcess
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.conditions import IfCondition

def launch_setup(context, *args, **kwargs):
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
    xacro_file = os.path.join(get_package_share_directory("leaper_urdf"), 'xacro', 'robot.xacro')
    robot_description = xacro.process_file(xacro_file).toxml()

    # 是否启动键盘控制节点
    keyBoard = True

    # 是否使用激光里程计
    rf2oTF = False
    
    # 仿真系统时间
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation/Gazebo clock'
    )

    # 是否启用 rosbag 录制
    declare_rosbag_record = DeclareLaunchArgument(
        'rosbag_record',
        default_value='false',
        description='Enable rosbag recording'
    )

    # 选择 slam 算法, 默认toolbox
    declare_slam = DeclareLaunchArgument(
        'slam',
        default_value='toolbox',
        description='slam method: gmapping or toolbox'
    )

    # slam_toolbox参数文件
    slam_params = os.path.join(
        get_package_share_directory('leaper_slam'),'config','toolbox_async.yaml'
    )

    # 条件启动 rosbag 录制
    rosbag_record = ExecuteProcess(
        cmd=[
            'ros2', 'bag', 'record',
            '/scan', '/tf', '/tf_static'
            '/imu_sensor_broadcaster/imu',
        ],
        output='screen',
        condition=IfCondition(LaunchConfiguration('rosbag_record'))
    )

    # 延时启动RVIZ
    rviz_node = TimerAction(
        period=5.0,  # 延迟5秒启动
        actions=[
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz_ocs2',
                output='screen',
                arguments=['-d' + os.path.join(get_package_share_directory('leaper_slam'), 'config', 'slam.rviz')]
            )
        ]
    )

    # 启动Gazebo
    gazebo_client_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [PathJoinSubstitution([FindPackageShare("gazebo_ros"), "launch", "gazebo.launch.py"])]
        ),
        # launch_arguments={'world': os.path.join(get_package_share_directory('leaper_gazebo'), 'world', 'roomMin.world'),"verbose": "false"}.items(),
        launch_arguments={'world': os.path.join(get_package_share_directory('leaper_gazebo'), 'world', 'roomMid.world'),"verbose": "false"}.items(),
        # launch_arguments={'world': os.path.join(get_package_share_directory('leaper_gazebo'), 'world', 'willowgarage.world'),"verbose": "false"}.items(),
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
        # prefix='strace -tt -e open,read,poll -o /tmp/strace.log',
        parameters=[{
		            'use_sim_time': True,
		            'simulation': True,
                    'odomEnable': True,
                    'slamEnable': True, 
                    'twistEnable': False, 
                    'tfEnable': not rf2oTF,
                    'keyBoard': keyBoard,
                    }]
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
                parameters=[slam_params,{'use_sim_time': True}],
                condition=IfCondition(
                    PythonExpression([
                        "'", LaunchConfiguration('slam'), "' == 'toolbox'"
                    ])
                )
            )
        ]
    )

    # slam_gmapping
    slam_gmapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('slam_gmapping'),
                'launch', 'slam_gmapping.launch.py'
            )
        ),
        condition=IfCondition(
            PythonExpression([
                "'", LaunchConfiguration('slam'), "' == 'gmapping'"
            ])
        )
    )
    
    # ================= rf2o =================    
    rf2o_node = Node(
        package='rf2o_laser_odometry',
        executable='rf2o_laser_odometry_node',
        name='rf2o_laser_odometry',
        output='screen',
        parameters=[{
                    'laser_scan_topic' : '/scan',
                    'odom_topic' : '/odom_rf2o',
                    'publish_tf' : rf2oTF,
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
            {'use_sim_time': True}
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

    return [
        declare_rosbag_record,
        rosbag_record,
        declare_use_sim_time,
        declare_slam,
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
                    rf2o_delayed,
                    # ekf_delayed,
                    slam_toolbox,
                    slam_gmapping,
                    keyboardcontrol
                    ], # 按顺序启动
            )
        ),
    ]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=launch_setup)])
