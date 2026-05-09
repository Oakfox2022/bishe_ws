import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():

    ld = LaunchDescription()
    pathPkg = FindPackageShare(package='leaper_urdf').find('leaper_urdf') 
    pathUrdf = os.path.join(pathPkg, f'urdf/leaper.urdf')
    pathRviz = os.path.join(pathPkg, f'config/leaper.rviz')

    # 根据机器人关节角度使用机器人的运动树模型进行正运动学推导计算所有link的3D姿态
    # 再将其转换为tf坐标信息，最后进行广播 (50Hz)
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        arguments=[pathUrdf]
        )
    
    # GUI发布的关节状态的值 (10Hz)
    joint_state_publisher_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        arguments=[pathUrdf]
        )

    rviz2_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', pathRviz],
        )

    ld.add_action(robot_state_publisher_node)
    ld.add_action(joint_state_publisher_node)
    ld.add_action(rviz2_node)
    return ld
