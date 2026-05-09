#pragma once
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
 * @file joystick.hpp
 * @author Leo (liaotengjun@saishukeji.com)
 * @brief 遥控手柄指令检索
 * @version 0.1
 * @date 2025-06-06
 *
 * @copyright Copyright (c) 2025
 *
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <iostream>
#include <fcntl.h>
#include <unistd.h>
#include <linux/joystick.h>
#include <cstring>

/**
 * @brief 遥控器映射
 *
 */
struct JoyCommand
{
    bool btnLB;
    bool btnLT;
    bool btnRB;
    bool btnRT;
    bool btnA;
    bool btnB;
    bool btnX;
    bool btnY;
    bool start;
    bool back;
    float axesLX;
    float axesLY;
    float axesRX;
    float axesRY;
    JoyCommand()
    {
        btnLB = false;
        btnLT = false;
        btnRB = false;
        btnRT = false;
        btnA = false;
        btnB = false;
        btnX = false;
        btnY = false;
        start = false;
        back = false;
        axesLX = 0.0;
        axesLY = 0.0;
        axesRX = 0.0;
        axesRY = 0.0;
    }
};

class Joysticks
{
public:
    Joysticks()
    {
        getJoystickMode();
    }
    ~Joysticks() {}

    /**
     * @brief 解析键值
     *
     * @param msg
     */
    JoyCommand getJoystick(sensor_msgs::msg::Joy::SharedPtr msg)
    {
        if (!init)
        {
            counter++;
            if (counter > 50)
            {
                init = true;
                counter = 0;
                getJoystickMode();
            }
        }

        JoyCommand cmd;

        if (jsMode == "BD2A") // 北通2代
        {
            // LB
            if (msg->buttons[4])
                cmd.btnLB = true;
            else
                cmd.btnLB = false;
            // LT
            if (msg->axes[2] != 1)
                cmd.btnLT = true;
            else
                cmd.btnLT = false;
            // RB
            if (msg->buttons[5])
                cmd.btnRB = true;
            else
                cmd.btnRB = false;
            // RT
            if (msg->axes[5] != 1)
                cmd.btnRT = true;
            else
                cmd.btnRT = false;
            // A
            if (msg->buttons[0])
                cmd.btnA = true;
            else
                cmd.btnA = false;
            // B
            if (msg->buttons[1])
                cmd.btnB = true;
            else
                cmd.btnB = false;
            // X
            if (msg->buttons[2])
                cmd.btnX = true;
            else
                cmd.btnX = false;
            // Y
            if (msg->buttons[3])
                cmd.btnY = true;
            else
                cmd.btnY = false;
            // Start
            if (msg->buttons[7])
                cmd.start = true;
            else
                cmd.start = false;
            // Back
            if (msg->buttons[6])
                cmd.back = true;
            else
                cmd.back = false;
            // LX
            cmd.axesLX = msg->axes[0];
            // LY
            cmd.axesLY = msg->axes[1];
            // RX
            cmd.axesRX = msg->axes[3];
            // RY
            cmd.axesRY = msg->axes[4];
        }
        else if (jsMode == "BD4A" || jsMode == "SW02") // 北通4代 | 星途2
        {
            // LB
            if (msg->buttons[6])
                cmd.btnLB = true;
            else
                cmd.btnLB = false;
            // LT
            if (msg->buttons[8])
                cmd.btnLT = true;
            else
                cmd.btnLT = false;
            // RB
            if (msg->buttons[7])
                cmd.btnRB = true;
            else
                cmd.btnRB = false;
            // RT
            if (msg->buttons[9])
                cmd.btnRT = true;
            else
                cmd.btnRT = false;
            // A
            if (msg->buttons[0])
                cmd.btnA = true;
            else
                cmd.btnA = false;
            // B
            if (msg->buttons[1])
                cmd.btnB = true;
            else
                cmd.btnB = false;
            // X
            if (msg->buttons[3])
                cmd.btnX = true;
            else
                cmd.btnX = false;
            // Y
            if (msg->buttons[4])
                cmd.btnY = true;
            else
                cmd.btnY = false;
            // Start
            if (msg->buttons[11])
                cmd.start = true;
            else
                cmd.start = false;
            // Back
            if (msg->buttons[10])
                cmd.back = true;
            else
                cmd.back = false;
            // LX
            cmd.axesLX = msg->axes[0];
            // LY
            cmd.axesLY = msg->axes[1];
            // RX
            cmd.axesRX = msg->axes[2];
            // RY
            cmd.axesRY = msg->axes[3];
        }

        return cmd;
    }

private:
    /**
     * @brief 从sysfs读取字符串
     *
     * @param path
     * @return std::string
     */
    std::string readSysfs(const std::string &path)
    {
        std::ifstream f(path);
        std::string value;
        f >> value;
        return value;
    }

    /**
     * @brief 获取手柄类型
     *
     */
    void getJoystickMode()
    {
        // 获取手柄名称
        char sysfs_path[256];
        for (size_t i = 0; i < 5; i++)
        {
            snprintf(sysfs_path, sizeof(sysfs_path), "/sys/class/input/js%d/device/id/", i); // jsX
            std::string vendor = readSysfs(std::string(sysfs_path) + "vendor");
            std::string product = readSysfs(std::string(sysfs_path) + "product");
            // std::cout << "---Vendor ID : " << vendor << std::endl;
            // std::cout << "---Product ID: " << product << std::endl;
            if (vendor == "045e" && product == "028e") // 北通二代
            {
                jsMode = "BD2A";
                printf("Joystick selected BD2A...");
                init = true;
                break;
            }
            else if (vendor == "20bc" && product == "5046") // 北通四代
            {
                jsMode = "BD4A";
                printf("Joystick selected BD4A...");
                init = true;
                break;
            }
            else if (vendor == "3537" && product == "1007") // 星途
            {
                jsMode = "SW02";
                printf("Joystick selected SW02...");
                init = true;
                break;
            }
        }

        for (int i = 12; i >= 0; i--)
        {
            snprintf(sysfs_path, sizeof(sysfs_path), "/sys/class/input/event%d/device/id/", i); // jsX
            std::string vendor = readSysfs(std::string(sysfs_path) + "vendor");
            std::string product = readSysfs(std::string(sysfs_path) + "product");
            // std::cout << "---Vendor ID : " << vendor << std::endl;
            // std::cout << "---Product ID: " << product << std::endl;
            if (vendor == "045e" && product == "028e") // 北通二代
            {
                jsMode = "BD2A";
                printf("Joystick selected BD2A...");
                init = true;
                break;
            }
            else if (vendor == "20bc" && product == "5046") // 北通四代
            {
                jsMode = "BD4A";
                printf("Joystick selected BD4A...");
                init = true;
                break;
            }
            else if (vendor == "3537" && product == "1007") // 星途
            {
                jsMode = "SW02";
                printf("Joystick selected SW02...");
                init = true;
                break;
            }
        }
    }

    std::string jsMode = "BD4A"; // 设置手柄类型（BD4A:北通蝙蝠4 | BD2A:北通蝙蝠2 | SW02:星途2）
    bool init = false;           // 手柄初始化标志
    int counter = 0;             // 初始化计数器
};
