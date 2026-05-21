import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.actions import TimerAction, ExecuteProcess

def generate_launch_description():
    # rosbag 文件路径
    rosbag_path = os.path.expanduser('~/bishe_USTB_fourlegs/bishe_ws/rosbag2')

    # 启动 rosbag 回放
    rosbag_play = ExecuteProcess(
        cmd=[
            'ros2', 'bag', 'play',
            rosbag_path,
            '--clock'
        ],
        output='screen',
    )

    # slam_toolbox参数文件
    slam_params = os.path.join(
        get_package_share_directory('leaper_slam'),'config','slam_toolbox_offline.yaml'
    )

    # 启动 slam_toolbox 离线建图
    slam_toolbox = Node(
        package='slam_toolbox',
        executable='sync_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_params,{'use_sim_time': True}]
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
        rosbag_play,
        slam_toolbox,
        rviz_node
    ])