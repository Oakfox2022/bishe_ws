#include <memory>
#include <algorithm>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

class ScanFixNode : public rclcpp::Node
{
public:
    ScanFixNode()
        : Node("scan_fix_node")
    {
        sub_scan_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan",
            10,
            std::bind(&ScanFixNode::scanCallback, this, std::placeholders::_1)
        );

        pub_scan_ = this->create_publisher<sensor_msgs::msg::LaserScan>(
            "/scan_fixed",
            10
        );

        RCLCPP_INFO(this->get_logger(), "scan_fix_node started");
    }

private:
    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        sensor_msgs::msg::LaserScan fixed_scan;

        // ===== Header =====
        fixed_scan.header = msg->header;

        // ===== Angle =====
        fixed_scan.angle_min = msg->angle_min;
        fixed_scan.angle_max = msg->angle_max;
        fixed_scan.angle_increment = msg->angle_increment;

        // ===== Time =====
        fixed_scan.time_increment = msg->time_increment;
        fixed_scan.scan_time = msg->scan_time;

        // ===== Range =====
        fixed_scan.range_min = msg->range_min;
        fixed_scan.range_max = msg->range_max;

        // ===== Reverse ranges =====
        fixed_scan.ranges = msg->ranges;
        std::reverse(fixed_scan.ranges.begin(), fixed_scan.ranges.end());

        // ===== Reverse intensities =====
        fixed_scan.intensities = msg->intensities;
        std::reverse(
            fixed_scan.intensities.begin(),
            fixed_scan.intensities.end()
        );

        pub_scan_->publish(fixed_scan);
    }

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_scan_;
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<ScanFixNode>();

    rclcpp::spin(node);

    rclcpp::shutdown();

    return 0;
}