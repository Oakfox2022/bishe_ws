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
 * @file imu.cpp
 * @author Leo (leo@saishukeji.com)
 * @brief IMU数据测试单元
 * @version 0.1
 * @date 2025-03-21
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "com/imu.hpp"
#include <iostream>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include "show/show.hpp"

int main(int argc, char *argv[])
{
    // ROS初始化
    rclcpp::init(argc, argv);                                                         // 初始化ROS2
    auto node = std::make_shared<rclcpp::Node>(                                       // 创建节点
        "imu",                                                                        // 节点名称
        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)); // 接收参数服务器

    // IMU数据发布
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pubImu;
    pubImu = node->create_publisher<sensor_msgs::msg::Imu>("/imu_sensor_broadcaster/imu", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local());

    // IMU串口通信初始化
    UartImu uartImu; // 串口通信：IMU
    if (!uartImu.init("/dev/ttyImu"))
    {
        std::cout << "[ERROR] IMU串口通信初始化失败!!!" << std::endl;
        return -1;
    }

    // 数据可视化
    std::unique_ptr<Showing> show = std::make_unique<Showing>(3, 0.03, true); // 初始化数据可视化
    show->setLabel(0, "Roll");
    show->setLabel(1, "Pitch");
    show->setLabel(2, "Yaw");

    std::chrono::time_point<std::chrono::steady_clock> timeLast; // 通信频率测试
    rclcpp::WallRate loop_rate(600);                             // 循环控制率: Hz

    while (rclcpp::ok())
    {
        if (uartImu.received) // 数据帧刷新
        {
            uartImu.received = false;
            auto msg = sensor_msgs::msg::Imu();

            // 设置IMU的头信息
            msg.header.stamp = node->get_clock()->now();
            msg.header.frame_id = "imu_link";
            // 线性加速度（m/s^2）
            msg.linear_acceleration.x = uartImu.data.accx;
            msg.linear_acceleration.y = uartImu.data.accy;
            msg.linear_acceleration.z = uartImu.data.accz;
            // 角速度（rad/s）
            msg.angular_velocity.x = uartImu.data.gyrox;
            msg.angular_velocity.y = uartImu.data.gyroy;
            msg.angular_velocity.z = uartImu.data.gyroz;
            // 旋转矩阵:四元数（x, y, z, w）
            tf2::Quaternion quat;
            quat.setRPY(uartImu.data.roll, uartImu.data.pitch, uartImu.data.yaw);
            msg.orientation.x = quat.x();
            msg.orientation.y = quat.y();
            msg.orientation.z = quat.z();
            msg.orientation.w = quat.w();

            pubImu->publish(msg);

            // 计算通信频率
            // auto timeNow = std::chrono::steady_clock::now();
            // std::chrono::duration<double> timeSpent = timeNow - timeLast;
            // timeLast = timeNow;
            // std::cout << "IMU-Frequency: " << 1.0 / timeSpent.count() << " Hz" << std::endl;

            // 数据可视化
            show->setData(0, uartImu.data.roll);
            show->setData(1, uartImu.data.pitch);
            show->setData(2, uartImu.data.yaw);
        }

        rclcpp::spin_some(node); // 调用spin_some来处理消息回调等事件
        loop_rate.sleep();       // 按照指定的频率进行休眠
    }

    show->close();      // 关闭数据图表
    uartImu.close();    // 关闭串口
    rclcpp::shutdown(); // 释放资源
    return 0;
}