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
 * @file controller.cpp
 * @author Leo (leo@saishukeji.com)
 * @brief 四足机器人运动控制器
 *
 * @version 0.1
 * @date 2025-03-04
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "controller.hpp"

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::Node::SharedPtr node = rclcpp::Node::make_shared("leaper_control");

    sleep(3);                                                            // 等待节点启动
    const double frequency = 500;                                        // 机器人控制频率Hz
    std::cout << "Greeting: " << std::endl;
    auto controller = std::make_shared<QuadController>(node, frequency); // 控制器初始化

    rclcpp::Rate rate(frequency); // 控制频率：Hz
    while (rclcpp::ok())
    {
        controller->running(); // 执行控制主逻辑
        rclcpp::spin_some(node);
        rate.sleep();
    }

    rclcpp::shutdown();
    return 0;
}
