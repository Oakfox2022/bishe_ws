/**
 * @file boot.cpp
 * @author Leo (liaotengjun@saishukeji.com)
 * @brief 机器人BOOT管理程序
 * @version 0.1
 * @date 2025-05-13
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "com/mcb.hpp"
#include <iostream>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <cstdlib>
#include <iostream>

int main(int argc, char *argv[])
{
    // ROS初始化
    rclcpp::init(argc, argv);                                                         // 初始化ROS2
    auto node = std::make_shared<rclcpp::Node>(                                       // 创建节点
        "boot",                                                                       // 节点名称
        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)); // 接收参数服务器

    // IMU串口通信初始化
    UartMcb uartMcb; // 串口通信：IMU
    if (!uartMcb.init("/dev/ttyMcb"))
    {
        std::cout << "[ERROR] MCB串口通信初始化失败!!!" << std::endl;
        return -1;
    }

    uartMcb.setBuzzerAudio(uartMcb.BUZZER_START); // 启动音效
    rclcpp::WallRate loop_rate(10);               // 循环控制率: Hz

    int countMap = 0;

    while (rclcpp::ok())
    {
        uartMcb.transmitHeart(100); // 发送心跳信号
        loop_rate.sleep();          // 按照指定的频率进行休眠

        // 任务处理
        if (uartMcb.task >= 0)
        {
            if (uartMcb.task > 0)
                RCLCPP_WARN(node->get_logger(), "\n---- Start Task %d!!! ----", uartMcb.task);

            switch (uartMcb.task)
            {
            case 0: // 结束所有任务
            {
                RCLCPP_WARN(node->get_logger(), "---- Kill All Task !!! ----");
                std::system("killall -9 gzserver gzclient launch controller joy_node rviz2 robot_state_publisher ldlidar async_slam_toolbox_node localization_slam_toolbox_node map_server follow speech"); // CMD指令
                std::system("pkill -f robot");
                std::system("pkill -f slam");
                std::system("pkill -f savemap");
                std::system("pkill -f copy");
                std::system("pkill -f navigation");
                std::system("pkill -f follow");
                std::system("pkill -f laser");
                std::system("pkill -f toolbox");
                std::system("pkill -f track");
                std::system("pkill -f bringup_launch");
                break;
            }

            case 1: // 启动任务: 遥控运动
            {
                std::string command =
                    "gnome-terminal -- bash -c '"
                    "source ~/.bashrc && source /opt/ros/humble/setup.bash && source /root/workspace/leaper_ros_kits/install/setup.bash && "
                    "export LD_LIBRARY_PATH=/opt/libtorch/lib:$LD_LIBRARY_PATH && "
                    "export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/usr/local/lib/ && export DISPLAY=:0.0 && "
                    "ros2 launch leaper_control robot.launch.py rviz:=false'";
                int ret = std::system(command.c_str()); // CMD指令
                if (ret != 0)
                    RCLCPP_WARN(node->get_logger(), "Failed to launch node. Error code: ");
                break;
            }

            case 2: // 启动任务: 遥控建图
            {
                std::string command =
                    "gnome-terminal -- bash -c '"
                    "source ~/.bashrc && source /opt/ros/humble/setup.bash && source /root/workspace/leaper_ros_kits/install/setup.bash && "
                    "export LD_LIBRARY_PATH=/opt/libtorch/lib:$LD_LIBRARY_PATH && "
                    "export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/usr/local/lib/ && export DISPLAY=:0.0 && "
                    "ros2 launch leaper_slam slam.launch.py rviz:=false'";
                int ret = std::system(command.c_str()); // CMD指令
                if (ret != 0)
                    RCLCPP_WARN(node->get_logger(), "Failed to launch node. Error code: ");
                break;
            }

            case 3: // 启动任务: 自主导航
            {
                std::string command =
                    "gnome-terminal -- bash -c '"
                    "source ~/.bashrc && source /opt/ros/humble/setup.bash && source /root/workspace/leaper_ros_kits/install/setup.bash && "
                    "export LD_LIBRARY_PATH=/opt/libtorch/lib:$LD_LIBRARY_PATH && "
                    "export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/usr/local/lib/ && export DISPLAY=:0.0 && "
                    "ros2 launch leaper_navigation navigation.launch.py rviz:=false'";
                int ret = std::system(command.c_str()); // CMD指令
                if (ret != 0)
                    RCLCPP_WARN(node->get_logger(), "Failed to launch node. Error code: ");
                break;
            }

            case 4: // 启动任务: 人像跟随
            {
                std::string command =
                    "gnome-terminal -- bash -c '"
                    "source ~/.bashrc && source /opt/ros/humble/setup.bash && source /root/workspace/leaper_ros_kits/install/setup.bash && "
                    "export LD_LIBRARY_PATH=/opt/libtorch/lib:$LD_LIBRARY_PATH && "
                    "export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/usr/local/lib/ && export DISPLAY=:0.0 && "
                    "ros2 launch leaper_vision follow.launch.py'";
                int ret = std::system(command.c_str()); // CMD指令
                if (ret != 0)
                    RCLCPP_WARN(node->get_logger(), "Failed to launch node. Error code: ");
                break;
            }

            case 5: // 启动任务: 大模型交互
            {
                std::string command =
                    "gnome-terminal -- bash -c '"
                    "source ~/.bashrc && source /opt/ros/humble/setup.bash && source /root/workspace/leaper_ros_kits/install/setup.bash && "
                    "export LD_LIBRARY_PATH=/opt/libtorch/lib:$LD_LIBRARY_PATH && "
                    "export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/usr/local/lib/ && export DISPLAY=:0.0 && "
                    "ros2 run leaper_speech speech'";
                int ret = std::system(command.c_str()); // CMD指令
                if (ret != 0)
                    RCLCPP_WARN(node->get_logger(), "Failed to launch node. Error code: ");
                break;
            }

            case 6: // 启动任务: 保存地图
            {
                if (countMap > 10)
                {
                    std::string command =
                        "gnome-terminal -- bash -c '"
                        "source ~/.bashrc && source /opt/ros/humble/setup.bash && source /root/workspace/leaper_ros_kits/install/setup.bash && "
                        "export LD_LIBRARY_PATH=/opt/libtorch/lib:$LD_LIBRARY_PATH && "
                        "export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/usr/local/lib/ && export DISPLAY=:0.0 && "
                        "ros2 launch leaper_slam savemap.launch.py'";
                    int ret = std::system(command.c_str()); // CMD指令
                    if (ret != 0)
                        RCLCPP_WARN(node->get_logger(), "Failed to launch node. Error code: ");
                }
                break;
            }

            default:
                break;
            }

            uartMcb.task = -1;
        }

        // 数据服务管理
        if (uartMcb.isGlove >= 0)
        {
            switch (uartMcb.isGlove)
            {
            case 0: // 启动任务: 关闭Glove
            {
                RCLCPP_WARN(node->get_logger(), "---- Kill foxglove_bridge !!! ----");
                std::system("killall -9 foxglove_bridge"); // CMD指令
                break;
            }
            case 1: // 启动任务: 启动Glove
            {
                RCLCPP_WARN(node->get_logger(), "---- Start foxglove_bridge !!! ----");
                std::string command =
                    "gnome-terminal -- bash -c '"
                    "source ~/.bashrc && source /opt/ros/humble/setup.bash && source /root/workspace/leaper_ros_kits/install/setup.bash && "
                    "export LD_LIBRARY_PATH=/opt/libtorch/lib:$LD_LIBRARY_PATH && "
                    "export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/usr/local/lib/ && export DISPLAY=:0.0 && "
                    "ros2 run foxglove_bridge foxglove_bridge'";
                int ret = std::system(command.c_str()); // CMD指令
                if (ret != 0)
                    RCLCPP_WARN(node->get_logger(), "Failed to launch node. Error code: ");
                break;
            }
            }

            uartMcb.isGlove = -1;
        }

        // 语音服务
        if (uartMcb.isSpeech >= 0)
        {
            switch (uartMcb.isSpeech)
            {
            case 0: // 启动任务: 关闭语音交互
            {
                RCLCPP_WARN(node->get_logger(), "---- Kill speech interaction !!! ----");
                std::system("killall -9 interaction"); // CMD指令
                break;
            }
            case 1: // 启动任务: 启动Glove
            {
                RCLCPP_WARN(node->get_logger(), "---- Start foxglove_bridge !!! ----");
                std::string command =
                    "gnome-terminal -- bash -c '"
                    "source ~/.bashrc && source /opt/ros/humble/setup.bash && source /root/workspace/leaper_ros_kits/install/setup.bash && "
                    "export LD_LIBRARY_PATH=/opt/libtorch/lib:$LD_LIBRARY_PATH && "
                    "export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/usr/local/lib/ && export DISPLAY=:0.0 && "
                    "ros2 run leaper_speech interaction'";
                int ret = std::system(command.c_str()); // CMD指令
                if (ret != 0)
                    RCLCPP_WARN(node->get_logger(), "Failed to launch node. Error code: ");
                break;
            }
            }

            uartMcb.isSpeech = -1;
        }

        // 保存地图计数
        countMap++;
        if (countMap >= 99999)
            countMap = 99999;
    }

    uartMcb.close();    // 关闭串口
    rclcpp::shutdown(); // 释放资源
    return 0;
}