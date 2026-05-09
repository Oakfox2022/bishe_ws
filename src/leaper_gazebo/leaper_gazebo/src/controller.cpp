/**
 * @file controller.cpp
 * @author Leo (liaotengjun@saishukeji.com)
 * @brief 四足机器人关节控制
 * @version 0.1
 * @date 2025-03-05
 *
 * @copyright Copyright (c) 2025
 *
 */

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

class LeaperJointController : public rclcpp::Node
{
public:
  LeaperJointController() : Node("leaper_joint_controller")
  {
    // 订阅关节状态
    joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", 10, std::bind(&LeaperJointController::joint_state_callback, this, std::placeholders::_1));

    // 初始化 12 个关节控制的发布者
    position_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/sim_position", 10);
    velocity_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/sim_velocity", 10);
    effort_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/sim_torque", 10);
    pd_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/sim_pd", 10);

    // 设定目标值（弧度, rad）
    target_positions_ = {0.0, 3.3, -2.3, 0.0, 3.3, -2.3, 0.0, 3.3, -2.3, 0.0, 3.3, -2.3};
    target_velocities_ = {1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
    target_torques_ = {10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0};
    target_pd_ = {50.0, 50.0, 50.0, 50.0, 50.0, 50.0, 50.0, 50.0, 50.0, 50.0, 50.0, 50.0, // Kp
                  5.0, 5.0, 5.0, 5.0, 5.0, 5.0, 5.0, 5.0, 5.0, 5.0, 5.0, 5.0};            // Kd

    // 定时器：5ms（200Hz）发送控制命令
    timer_ = this->create_wall_timer(std::chrono::milliseconds(50), std::bind(&LeaperJointController::send_commands, this));
  }

private:
  void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    joint_positions_ = msg->position;
    joint_velocities_ = msg->velocity;
    joint_efforts_ = msg->effort;
  }

  void send_commands()
  {
    std_msgs::msg::Float64MultiArray position_msg, velocity_msg, effort_msg, pd_msg, kd_msg;

    position_msg.data = target_positions_;
    velocity_msg.data = target_velocities_;
    effort_msg.data = target_torques_;
    pd_msg.data = target_pd_;

    position_pub_->publish(position_msg);
    velocity_pub_->publish(velocity_msg);
    effort_pub_->publish(effort_msg);
    pd_pub_->publish(pd_msg);

    RCLCPP_INFO(this->get_logger(), "Sent joint control commands at 200Hz!");
  }

  // ROS2 相关组件
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr position_pub_, velocity_pub_, effort_pub_, pd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  // 关节状态 & 目标控制变量
  std::vector<double> joint_positions_, joint_velocities_, joint_efforts_;
  std::vector<double> target_positions_, target_velocities_, target_torques_, target_pd_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LeaperJointController>());
  rclcpp::shutdown();
  return 0;
}
