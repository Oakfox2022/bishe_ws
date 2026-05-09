/**
 * @file controller.cpp
 * @author Leo (liaotengjun@saishukeji.com)
 * @brief 四足机器人仿真控制插件
 * @version 0.1
 * @date 2025-03-05
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "../include/controller.h"

namespace leaper_controller
{
    using CIT = controller_interface::interface_configuration_type;

    /**
     * @brief 初始化控制器，从参数服务器获取配置参数
     *
     * 该函数尝试从ROS2参数服务器自动声明并获取控制器所需的各种配置参数，
     * 包括关节名称、接口类型、IMU信息、位姿参数等。如果在初始化过程中
     * 发生异常，会输出错误信息并返回错误状态。
     *
     * @return controller_interface::CallbackReturn
     */
    controller_interface::CallbackReturn LeaperController::on_init()
    {
        try
        {
            // 从参数服务器获取配置参数
            jointNames = auto_declare<std::vector<std::string>>("joints", jointNames);
            commandInterfaceTypes = auto_declare<std::vector<std::string>>("command_interfaces", commandInterfaceTypes);
            stateInterfaceTypes = auto_declare<std::vector<std::string>>("state_interfaces", stateInterfaceTypes);

            // IMU相关配置
            imuName = auto_declare<std::string>("imu_name", imuName);
            baseName = auto_declare<std::string>("base_name", baseName);
            imuInterfaceTypes = auto_declare<std::vector<std::string>>("imu_interfaces", stateInterfaceTypes);
            commandPrefix = auto_declare<std::string>("command_prefix", commandPrefix);
            feetNames = auto_declare<std::vector<std::string>>("feet_names", feetNames);
        }
        catch (const std::exception &e)
        {
            fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
            return controller_interface::CallbackReturn::ERROR;
        }

        return CallbackReturn::SUCCESS;
    }

    /**
     * @brief 定义控制器需要访问的状态接口(关节位置、速度、力矩)
     *
     * @return controller_interface::InterfaceConfiguration
     */
    controller_interface::InterfaceConfiguration LeaperController::state_interface_configuration() const
    {
        controller_interface::InterfaceConfiguration conf = {CIT::INDIVIDUAL, {}};
        conf.names.reserve(jointNames.size() * stateInterfaceTypes.size());
        for (const auto &joint_name : jointNames)
        {
            for (const auto &interface_type : stateInterfaceTypes)
                conf.names.push_back(joint_name + "/" += interface_type);
        }
        for (const auto &interface_type : imuInterfaceTypes)
            conf.names.push_back(imuName + "/" += interface_type);

        return conf;
    }

    /**
     * @brief 获取命令接口的配置信息
     *
     * @return 包含命令接口配置信息的结构体
     */
    controller_interface::InterfaceConfiguration LeaperController::command_interface_configuration() const
    {
        controller_interface::InterfaceConfiguration conf = {CIT::INDIVIDUAL, {}};
        conf.names.reserve(jointNames.size() * commandInterfaceTypes.size());
        for (const auto &joint_name : jointNames) // 遍历所有关节名称
        {
            for (const auto &interface_type : commandInterfaceTypes)
            {
                if (!commandPrefix.empty())
                    conf.names.push_back(commandPrefix + "/" + joint_name + "/" += interface_type);
                else
                    conf.names.push_back(joint_name + "/" += interface_type);
            }
        }
        return conf;
    }

    /**
     * @brief 配置控制器，订阅控制输入消息
     *
     * 该函数在控制器配置阶段被调用，主要用于创建控制输入消息的订阅器，
     * 并在接收到消息时更新控制器组件的控制输入。
     *
     */
    controller_interface::CallbackReturn LeaperController::on_configure(const rclcpp_lifecycle::State & /*previous_state*/)
    {
        // 订阅关节控制消息：角度
        subPosition = get_node()->create_subscription<std_msgs::msg::Float64MultiArray>(
            "/sim_position", rclcpp::QoS(rclcpp::KeepLast(30)).reliable(), [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg)
            {
                if(stateCtrl.commandInterfacePositions.size()>=12)
                {
                    for (int i = 0; i < 12; i++)
                        stateCtrl.commandInterfacePositions[i].get().set_value(msg->data[i]); 
                } });

        // 订阅关节控制消息：速度
        subVelocity = get_node()->create_subscription<std_msgs::msg::Float64MultiArray>(
            "/sim_velocity", rclcpp::QoS(rclcpp::KeepLast(30)).reliable(), [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg)
            {
                if(stateCtrl.commandInterfaceVelocities.size()>=12)
                {
                    for (int i = 0; i < 12; i++)
                        stateCtrl.commandInterfaceVelocities[i].get().set_value(msg->data[i]); 
                } });

        // 订阅关节控制消息：力矩
        subTorque = get_node()->create_subscription<std_msgs::msg::Float64MultiArray>(
            "/sim_torque", rclcpp::QoS(rclcpp::KeepLast(30)).reliable(), [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg)
            {
                if(stateCtrl.commandInterfaceTorques.size()>=12)
                {
                    for (int i = 0; i < 12; i++)
                        stateCtrl.commandInterfaceTorques[i].get().set_value(msg->data[i]); 
                } });

        // 订阅关节控制消息：PD参数
        subPd = get_node()->create_subscription<std_msgs::msg::Float64MultiArray>(
            "/sim_pd", rclcpp::QoS(rclcpp::KeepLast(30)).reliable(), [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg)
            {
                if(stateCtrl.commandInterfaceKps.size()>=12 && stateCtrl.commandInterfaceKds.size()>=12)
                {
                    for (int i = 0; i < 12; i++)
                    {
                        stateCtrl.commandInterfaceKps[i].get().set_value(msg->data[i]); 
                        stateCtrl.commandInterfaceKds[i].get().set_value(msg->data[i+12]); 
                    }
                } });

        return CallbackReturn::SUCCESS;
    }

    /**
     * @brief 激活控制器，清理向量并分配命令接口
     *
     * 该函数在控制器激活阶段被调用，主要完成以下任务：
     * 1. 清空控制器组件中的向量，以处理重启情况。
     * 2. 遍历命令接口，将其分配到对应的映射中。
     *
     * @param previous_state 上一个生命周期状态，此参数未使用
     * @return controller_interface::CallbackReturn 激活结果，成功返回SUCCESS
     */
    controller_interface::CallbackReturn LeaperController::on_activate(const rclcpp_lifecycle::State & /*previous_state*/)
    {
        // clear out vectors in case of restart
        stateCtrl.clear();

        // assign command interfaces
        for (auto &interface : command_interfaces_)
        {
            std::string interface_name = interface.get_interface_name();
            if (const size_t pos = interface_name.find('/'); pos != std::string::npos)
                commandInterfaceMap[interface_name.substr(pos + 1)]->push_back(interface);

            else
                commandInterfaceMap[interface_name]->push_back(interface);
        }

        // assign state interfaces
        for (auto &interface : state_interfaces_)
        {
            if (interface.get_prefix_name() == imuName)
                stateCtrl.stateInterfaceImu.emplace_back(interface);
            else
            {
                stateInterfaceMap[interface.get_interface_name()]->push_back(interface);
            }
        }

        return CallbackReturn::SUCCESS;
    }

    /**
     * @brief 更新控制器的状态 (程序主循环)
     *
     */
    controller_interface::return_type LeaperController::update(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
    {
        // // 机器人姿态
        // for (int i = 0; i < 4; i++)
        // {
        //     // 关节角度
        //     KDL::JntArray posArray(3);
        //     posArray(0) = stateCtrl.stateInterfacePositions[i * 3].get().get_value();
        //     posArray(1) = stateCtrl.stateInterfacePositions[i * 3 + 1].get().get_value();
        //     posArray(2) = stateCtrl.stateInterfacePositions[i * 3 + 2].get().get_value();

        //     // 关节速度
        //     KDL::JntArray velArray(3);
        //     velArray(0) = stateCtrl.stateInterfaceVelocities[i * 3].get().get_value();
        //     velArray(1) = stateCtrl.stateInterfaceVelocities[i * 3 + 1].get().get_value();
        //     velArray(2) = stateCtrl.stateInterfaceVelocities[i * 3 + 2].get().get_value();
        // }

        // // IMU数据获取
        // Quat quat;
        // quat << stateCtrl.stateInterfaceImu[0].get().get_value(),
        //     stateCtrl.stateInterfaceImu[1].get().get_value(),
        //     stateCtrl.stateInterfaceImu[2].get().get_value(),
        //     stateCtrl.stateInterfaceImu[3].get().get_value();
        // RotMat rotation = quatToRotMat(quat);

        // Vec3 gyro;
        // gyro << stateCtrl.stateInterfaceImu[4].get().get_value(),
        //     stateCtrl.stateInterfaceImu[5].get().get_value(),
        //     stateCtrl.stateInterfaceImu[6].get().get_value();

        // Vec3 acceleration;
        // acceleration << stateCtrl.stateInterfaceImu[7].get().get_value(),
        //     stateCtrl.stateInterfaceImu[8].get().get_value(),
        //     stateCtrl.stateInterfaceImu[9].get().get_value();

        return controller_interface::return_type::OK;
    }

    /**
     * @brief 停用控制器
     *
     * 此函数在控制器停用阶段被调用，可用于执行一些清理操作。
     *
     */
    controller_interface::CallbackReturn LeaperController::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/)
    {
        release_interfaces();
        return CallbackReturn::SUCCESS;
    }

    /**
     * @brief 清除所有资源
     *
     */
    controller_interface::CallbackReturn LeaperController::on_cleanup(const rclcpp_lifecycle::State & /*previous_state*/)
    {
        return CallbackReturn::SUCCESS;
    }

    /**
     * @brief 处理控制器错误情况
     *
     * 当控制器在运行过程中出现错误时，此函数会被调用。目前该函数简单地返回成功状态，
     * 在实际应用中，可以在此添加更多的错误处理逻辑，如记录错误日志、进行资源清理等。
     *
     */
    controller_interface::CallbackReturn LeaperController::on_error(const rclcpp_lifecycle::State & /*previous_state*/)
    {
        return CallbackReturn::SUCCESS;
    }

    /**
     * @brief 处理控制器关闭情况
     *
     * 当控制器需要关闭时，此函数会被调用。目前该函数简单地返回成功状态，
     * 在实际应用中，可以在此添加资源释放、状态保存等操作。
     *
     */
    controller_interface::CallbackReturn LeaperController::on_shutdown(const rclcpp_lifecycle::State & /*previous_state*/)
    {
        return CallbackReturn::SUCCESS;
    }
}

#include "pluginlib/class_list_macros.hpp"
// 导出 LeaperController 类作为插件，以便ROS2系统可以加载和使用该控制器
PLUGINLIB_EXPORT_CLASS(leaper_controller::LeaperController, controller_interface::ControllerInterface);
