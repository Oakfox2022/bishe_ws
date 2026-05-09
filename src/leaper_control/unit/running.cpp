/**
 ********************************************************************************************************
 *                                               示例代码
 *                                             EXAMPLE  CODE
 *
 *                      (c) Copyright 2024; SaiShu.Lcc.; Leo; https://bjsstech.com
 *                                   版权所属[SASU-北京赛曙科技有限公司]
 *
 *            The code is for internal use only, not for commercial transactions(开源学习).
 *            The code ADAPTS the corresponding hardware circuit board(代码适配四足机器人-Leaper),
 *            The specific details consult the professional(欢迎联系我们,代码持续更正，敬请关注相关开源渠道).
 *********************************************************************************************************
 * @file running.cpp
 * @author Leo (leo@saishukeji.com)
 * @brief 机械臂运动控制
 * @version 0.1
 * @date 2024-09-29
 *
 * @copyright Copyright (c) 2024
 *
 */

#include <iostream>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include "../include/com/leg.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

void callbackJointState(const sensor_msgs::msg::JointState::SharedPtr msg);
JointPose jointsLeft[6], jointsRight[6]; // 关节姿态信息

int main(int argc, char *argv[])
{
    // ROS初始化
    rclcpp::init(argc, argv);                                                         // 初始化ROS2
    auto node = std::make_shared<rclcpp::Node>(                                       // 创建节点
        "running",                                                                    // 节点名称
        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)); // 接收参数服务器

    // 创建订阅者，用于接收运动命令
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subJoints;
    subJoints = node->create_subscription<sensor_msgs::msg::JointState>("joint_states", rclcpp::SystemDefaultsQoS(), callbackJointState);

    // 串口通信初始化
    UartLeg uartLeft;
    UartLeg uartRight;
    if (!uartLeft.init("/dev/ttyLeft", uartLeft.LEG_LEFT) || !uartRight.init("/dev/ttyRight", uartLeft.LEG_RIGHT))
    {
        std::cout << "[ERROR] 串口通信初始化失败!!! " << std::endl;
        return -1;
    }
    uartLeft.setEnaJoint(uartLeft.JOINT_ALL, true);   // 关节使能
    uartRight.setEnaJoint(uartRight.JOINT_ALL, true); // 关节使能

    rclcpp::WallRate loop_rate(10); // 循环控制率: 30Hz
    while (rclcpp::ok())
    {
        uartLeft.transmitHeart(10);  // 发送心跳信号: 10ms;
        uartRight.transmitHeart(10); // 发送心跳信号: 10ms;
        rclcpp::spin_some(node);     // 调用spin_some来处理消息回调等事件
        loop_rate.sleep();           // 按照指定的频率进行休眠

        uartLeft.setPoseJoint(jointsLeft);   // 串口通信控制机械臂
        uartRight.setPoseJoint(jointsRight); // 串口通信控制机械臂
    }
    uartLeft.setEnaJoint(uartLeft.JOINT_ALL, false);   // 关节使能
    uartRight.setEnaJoint(uartRight.JOINT_ALL, false); // 关节使能

    // 释放资源
    rclcpp::shutdown();
    return 0;
}

/**
 * @brief 接收机械臂控制指令
 *
 * @param msg
 */
void callbackJointState(const sensor_msgs::msg::JointState::SharedPtr msg)
{
    for (int i = 0; i < (int)msg->name.size(); i++)
    {
        int left = -1;
        int right = -1;

        if (msg->name[i] == "Joint_FL_Hip")
            left = 0;
        else if (msg->name[i] == "Joint_FL_Thigh")
            left = 1;
        else if (msg->name[i] == "Joint_FL_Calf")
            left = 2;
        else if (msg->name[i] == "Joint_BL_Hip")
            left = 3;
        else if (msg->name[i] == "Joint_BL_Thigh")
            left = 4;
        else if (msg->name[i] == "Joint_BL_Calf")
            left = 5;

        else if (msg->name[i] == "Joint_FR_Hip")
            right = 0;
        else if (msg->name[i] == "Joint_FR_Thigh")
            right = 1;
        else if (msg->name[i] == "Joint_FR_Calf")
            right = 2;
        else if (msg->name[i] == "Joint_BR_Hip")
            right = 3;
        else if (msg->name[i] == "Joint_BR_Thigh")
            right = 4;
        else if (msg->name[i] == "Joint_BR_Calf")
            right = 5;

        if (left >= 0)
        {
            jointsLeft[left].position = msg->position[i]; // 角度
            jointsLeft[left].kp = 10.0;
            jointsLeft[left].kd = 5.0;
            jointsLeft[left].velocity = 0.0; // 角速度
            jointsLeft[left].torque = 0.0;   // 扭矩
        }
        else if (right >= 0)
        {
            jointsRight[right].position = msg->position[i]; // 角度
            jointsRight[right].kp = 10.0;
            jointsRight[right].kd = 5.0;
            jointsRight[right].velocity = 0.0; // 角速度
            jointsRight[right].torque = 0.0;   // 扭矩
        }
    }
}
