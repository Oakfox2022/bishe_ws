/**
 * @file feedback.cpp
 * @author Leo (liaotengjun@saishukeji.com)
 * @brief 机器人关节状态反馈
 * @version 0.1
 * @date 2025-05-08
 *
 * @copyright Copyright (c) 2025
 *
 */

#include <iostream>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include "../include/com/leg.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

UartLeg uartLeft;
UartLeg uartRight;
void getJointState();
rclcpp::Node::SharedPtr node;
rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pubJointState;

int main(int argc, char *argv[])
{
    // ROS初始化
    rclcpp::init(argc, argv);                                                         // 初始化ROS2
    node = std::make_shared<rclcpp::Node>(                                            // 创建节点
        "feedback",                                                                   // 节点名称
        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)); // 接收参数服务器

    // 创建发布者，用于发布关节状态
    pubJointState = node->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);

    // 串口通信初始化
    if (!uartLeft.init("/dev/ttyLeft", uartLeft.LEG_LEFT) || !uartRight.init("/dev/ttyRight", uartLeft.LEG_RIGHT))
    {
        std::cout << "[ERROR] 串口通信初始化失败!!! " << std::endl;
        return -1;
    }
    uartLeft.setEnaJoint(uartLeft.JOINT_ALL, false);   // 关节使能
    uartRight.setEnaJoint(uartRight.JOINT_ALL, false); // 关节使能

    rclcpp::WallRate loop_rate(10); // 循环控制率: 30Hz
    while (rclcpp::ok())
    {
        uartLeft.transmitHeart(10);  // 发送心跳信号: 10ms;
        uartRight.transmitHeart(10); // 发送心跳信号: 10ms;
        rclcpp::spin_some(node);     // 调用spin_some来处理消息回调等事件
        loop_rate.sleep();           // 按照指定的频率进行休眠

        getJointState(); // 获取关节状态
    }

    // 释放资源
    rclcpp::shutdown();
    return 0;
}

/**
 * @brief 获取机器人关节状态
 *
 */
void getJointState()
{
    JointPose joints[12]; // 关节姿态信息

    for (int i = 0; i < 3; i++)
    {
        // FR
        joints[i].position = uartRight.jointStates[i].position; // 角度
        joints[i].velocity = uartRight.jointStates[i].velocity; // 速度
        joints[i].torque = uartRight.jointStates[i].torque;     // 力矩
        // FL
        joints[i + 3].position = uartLeft.jointStates[i].position; // 角度
        joints[i + 3].velocity = uartLeft.jointStates[i].velocity; // 速度
        joints[i + 3].torque = uartLeft.jointStates[i].torque;     // 力矩
        // BR
        joints[i + 6].position = uartRight.jointStates[i + 3].position; // 角度
        joints[i + 6].velocity = uartRight.jointStates[i + 3].velocity; // 速度
        joints[i + 6].torque = uartRight.jointStates[i + 3].torque;     // 力矩
        // BL
        joints[i + 9].position = uartLeft.jointStates[i + 3].position; // 角度
        joints[i + 9].velocity = uartLeft.jointStates[i + 3].velocity; // 速度
        joints[i + 9].torque = uartLeft.jointStates[i + 3].torque;     // 力矩
    }

    // 发布关节状态
    sensor_msgs::msg::JointState msgJoints;
    msgJoints.header.stamp = node->now();
    msgJoints.name = {
        "Joint_FR_Hip",
        "Joint_FR_Thigh",
        "Joint_FR_Calf",
        "Joint_FL_Hip",
        "Joint_FL_Thigh",
        "Joint_FL_Calf",
        "Joint_BR_Hip",
        "Joint_BR_Thigh",
        "Joint_BR_Calf",
        "Joint_BL_Hip",
        "Joint_BL_Thigh",
        "Joint_BL_Calf"}; // 规划组两个机械臂的关节状态
    msgJoints.position = {
        joints[0].position,
        joints[1].position,
        joints[2].position,
        joints[3].position,
        joints[4].position,
        joints[5].position,
        joints[6].position,
        joints[7].position,
        joints[8].position,
        joints[9].position,
        joints[10].position,
        joints[11].position}; // 关节实际位置
    msgJoints.velocity = {
        joints[0].velocity,
        joints[1].velocity,
        joints[2].velocity,
        joints[3].velocity,
        joints[4].velocity,
        joints[5].velocity,
        joints[6].velocity,
        joints[7].velocity,
        joints[8].velocity,
        joints[9].velocity,
        joints[10].velocity,
        joints[11].velocity}; // 关节实际速度
    msgJoints.effort = {
        joints[0].torque,
        joints[1].torque,
        joints[2].torque,
        joints[3].torque,
        joints[4].torque,
        joints[5].torque,
        joints[6].torque,
        joints[7].torque,
        joints[8].torque,
        joints[9].torque,
        joints[10].torque,
        joints[11].torque}; // 关节实际力矩

    pubJointState->publish(msgJoints);
}