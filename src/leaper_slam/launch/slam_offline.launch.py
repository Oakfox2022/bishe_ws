import os
import xacro
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.actions import TimerAction, ExecuteProcess
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.conditions import IfCondition

def generate_launch_description():
    xacro_file = os.path.join(get_package_share_directory("leaper_urdf"), 'xacro', 'robot.xacro')
    robot_description = xacro.process_file(xacro_file).toxml()

    # rosbag 文件路径
    rosbag_path = os.path.expanduser('~/bishe_USTB_fourlegs/bishe_ws/rosbag2')

    # 仿真系统时间
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation/Gazebo clock'
    )

    declare_rate = DeclareLaunchArgument(
        'rate',
        default_value='1.0',
        description='rosbag play rate'
    )

    # 选择 slam 算法, 默认toolbox
    declare_slam = DeclareLaunchArgument(
        'slam',
        default_value='toolbox',
        description='slam method: gmapping or toolbox'
    )

    # 选择里程计, 默认rf2o
    declare_odom = DeclareLaunchArgument(
        'odom',
        default_value='rf2o',
        description='odom: imu or rf2o'
    )

    # 启动 rosbag 回放
    rosbag_play_imu = ExecuteProcess(
        cmd=[
            'ros2', 'bag', 'play',
            rosbag_path,
            # '--topics',
            # '/scan',
            # '/tf',
            # '/tf_static',
            # '/imu_sensor_broadcaster/imu',
            # '/odom',
            '--clock',
            '--rate', LaunchConfiguration('rate')
        ],
        output='screen',
        condition=IfCondition(
            PythonExpression([
                "'", LaunchConfiguration('odom'), "' == 'imu'"
            ])
        )
    )

    rosbag_play_rf2o = ExecuteProcess(
        cmd=[
            'ros2', 'bag', 'play',
            rosbag_path,
            '--topics',
            '/scan',
            # '/tf_static',
            '/imu_sensor_broadcaster/imu',
            '/odom',
            '--clock',
            '--rate', LaunchConfiguration('rate')
        ],
        output='screen',
        condition=IfCondition(
            PythonExpression([
                "'", LaunchConfiguration('odom'), "' == 'rf2o'"
            ])
        )
    )

    # ================= robot_state_publisher =================    
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'publish_frequency': 20.0,
                'use_tf_static': True,
                'ignore_timestamp': True,
                'robot_description': robot_description,
            }],
        condition=IfCondition(
            PythonExpression([
                "'", LaunchConfiguration('odom'), "' == 'rf2o'"
            ])
        )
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
        condition=IfCondition(
            PythonExpression([
                "'", LaunchConfiguration('odom'), "' == 'rf2o'"
            ])
        )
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
        output='screen',
        condition=IfCondition(
            PythonExpression([
                "'", LaunchConfiguration('odom'), "' == 'rf2o'"
            ])
        )
    )

    # 启动 slam_toolbox 离线建图
    slam_toolbox = Node(
        package='slam_toolbox',
        executable='sync_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            os.path.join(get_package_share_directory("leaper_slam"), "config", "slam_toolbox_offline.yaml"),
            {'use_sim_time': LaunchConfiguration('use_sim_time')}
        ],
        condition=IfCondition(
            PythonExpression([
                "'", LaunchConfiguration('slam'), "' == 'toolbox'"
            ])
        )
    )

    # slam_gmapping
    slam_gmapping = Node(
        package='slam_gmapping', 
        executable='slam_gmapping', 
        output='screen', 
        parameters=[
            os.path.join(get_package_share_directory("leaper_slam"), "config", "slam_gmapping.yaml"),
            {'use_sim_time': LaunchConfiguration('use_sim_time')}
        ],
        condition=IfCondition(
            PythonExpression([
                "'", LaunchConfiguration('slam'), "' == 'gmapping'"
            ])
        )
    )
    
    # 延时启动RVIZ
    rviz_node = TimerAction(
        period=1.0,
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

    return LaunchDescription([
        declare_use_sim_time,
        declare_rate,
        declare_slam,
        declare_odom,
        robot_state_publisher,
        rosbag_play_imu,
        rosbag_play_rf2o,
        rf2o_node,
        # ekf,
        slam_toolbox,
        slam_gmapping,
        rviz_node
    ])