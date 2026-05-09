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
 * @file links.cpp
 * @author Leo (leo@saishukeji.com)
 * @brief 测量机器人Links的长度
 * @version 0.1
 * @date 2025-04-18
 *
 * @copyright Copyright (c) 2025
 *
 */

#include <memory>
#include <chrono>
#include <cmath>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "geometry_msgs/msg/transform_stamped.hpp"

using namespace std::chrono_literals;

class LinkLengthNode : public rclcpp::Node
{
public:
    LinkLengthNode()
        : Node("links"), tf_buffer_(this->get_clock()), tf_listener_(tf_buffer_)
    {
        from_link = "Link_FL_Hip"; // 待测量Links名称
        to_link = "Link_FL_Thigh"; // 待测量Links名称
        timer_ = this->create_wall_timer(1000ms, std::bind(&LinkLengthNode::check_distance, this));
    }

private:
    void check_distance()
    {
        RCLCPP_INFO(this->get_logger(), " ");
        for (int i = 0; i < 3; i++)
        {
            if (i == 0)
            {
                from_link = "Link_FL_Hip"; // 待测量Links名称
                to_link = "Link_FL_Thigh"; // 待测量Links名称
            }
            else if (i == 1)
            {
                from_link = "Link_FL_Thigh"; // 待测量Links名称
                to_link = "Link_FL_Calf";    // 待测量Links名称
            }
            else if (i == 2)
            {
                from_link = "Link_FL_Calf"; // 待测量Links名称
                to_link = "Link_FL_Foot";   // 待测量Links名称
            }
            try
            {
                geometry_msgs::msg::TransformStamped transformStamped =
                    tf_buffer_.lookupTransform(from_link, to_link, tf2::TimePointZero);
                double dx = transformStamped.transform.translation.x;
                double dy = transformStamped.transform.translation.y;
                double dz = transformStamped.transform.translation.z;
                double distance = std::sqrt(dx * dx + dy * dy + dz * dz);
                RCLCPP_INFO(this->get_logger(), "Len from '%s' to '%s': %.4fm", from_link.c_str(), to_link.c_str(), distance);
            }
            catch (const tf2::TransformException &ex)
            {
                RCLCPP_WARN(this->get_logger(), "Could not transform %s to %s: %s", from_link.c_str(), to_link.c_str(), ex.what());
            }
        }
        RCLCPP_INFO(this->get_logger(), " ");
    }

    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::string from_link;
    std::string to_link;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LinkLengthNode>());
    rclcpp::shutdown();
    return 0;
}
