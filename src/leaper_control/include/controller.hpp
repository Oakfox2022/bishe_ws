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
 * @file controller.h
 * @author Leo (liaotengjun@saishukeji.com)
 * @brief 四足机器人运动控制器
 * @version 0.1
 * @date 2025-03-05
 *
 * @copyright Copyright (c) 2025
 *
 */

#include <string>
#include <iostream>
#include <fstream>
#include <unistd.h>
#include <csignal>
#include <sched.h>
#include "yaml-cpp/yaml.h"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/string.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>
#include "com/imu.hpp"
#include "com/leg.hpp"
#include "utils/motion.hpp"
#include "gait/waving.hpp"
#include "ctrl/balance.hpp"
#include "utils/state.hpp"
#include "utils/mybot.hpp"
#include "utils/mathTools.hpp"
#include "utils/mathTypes.hpp"
#include "utils/joystick.hpp"
#include "fsm/fsm.hpp"
#include "fsm/downFixed.hpp"
#include "fsm/standFixed.hpp"
#include "fsm/passive.hpp"
#include "fsm/standFree.hpp"
#include "fsm/trotting.hpp"
#include "fsm/balance.hpp"
#include "fsm/swing.hpp"
#include "fsm/stepping.hpp"
#include "fsm/trotMpc.hpp"
// #include "fsm/running.hpp"
#include "show/show.hpp"

class QuadController
{
private:
    struct FsmStates
    {
        FSMState *nothing;         // 无效状态
        FsmPassive *passive;       // 阻尼伏地
        FsmDownFixed *fixedDown;   // 锁定下伏
        FsmStandFixed *fixedStand; // 锁定站立
        FsmStandFree *freeStand;   // 自由站立
        FsmBalance *balance;       // 平衡测试
        FsmSwing *swing;           // 摆腿测试
        FsmStepping *stepping;     // 踏步测试
        FsmTrotting *trotting;     // 自由行走
        FsmTrotMpc *trotMpc;       // 自由行走
        // FsmRunning *running;       // 运行

        void deposes()
        {
            delete nothing;
            delete passive;
            delete fixedDown;
            delete fixedStand;
            delete freeStand;
            delete balance;
            delete swing;
            delete stepping;
            delete trotting;
            delete trotMpc;
            // delete running;
        }
    };

    rclcpp::Node::SharedPtr node;
    Motions *motions; // 关节控制组件

    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subDescription;                                     // 机器人模型订阅
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subImu;                                             // IMU订阅
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr subJoy;                                             // 订阅遥控手柄信息
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subKey;                                             // 订阅键盘信息
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subJointState;                               // 关节状态订阅
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subCmdVel;                                      // 订阅速控话题
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pubPosition, pubVelocity, pubTorque, pubPd; // 关节控制数据发布
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubOdom;                                             // 发布里程计信息
    std::unique_ptr<tf2_ros::TransformBroadcaster> transOdom;                                                  // 发布TF信息

    RobotState *states = new RobotState(); // 机器人状态接收
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pubJointState;
    std::chrono::time_point<std::chrono::steady_clock> timeLast; // 控制频率测试
    UartLeg uartLeft;                                            // 串口通信：左侧Leg
    UartLeg uartRight;                                           // 串口通信：右侧Leg
    UartImu uartImu;                                             // 串口通信：IMU
    bool enMotor = false;                                        // 电机使能标志
    bool joyPressed = false;                                     // 手柄按键按下标志
    FSMState *stateNow, *stateNext;                              // FSM状态机当前状态和下一状态
    FsmMode modeNext = FsmMode::NOTHING;                         // FSM状态机下一状态名称
    FsmStates fsmStates;                                         // FSM状态列表
    bool nextFsm = false;                                        // FSM状态机切换标志
    bool plotting = false;                                       // 是否启动数据可视化
    std::unique_ptr<Showing> show;                               // 数据可视化
	Joysticks joysticks;                                         // 遥控手柄组件

    /**
     * @brief 电机关节使能/使能
     *
     */
    void setEnaJoint(bool enable)
    {
        if (motions->simulation) // 仿真
            return;

        if (enable)
        {
            for (int i = 0; i < 12; i++)
            {
                motions->ctrls->joints[i].position = 0.0; // 角度
                motions->ctrls->joints[i].velocity = 0.0; // 速度
                motions->ctrls->joints[i].torque = 0.0;   // 力矩
            }
            for (int i = 0; i < 4; i++)
            {
                for (int j = 0; j < 3; j++)
                {
                    motions->ctrls->joints[i * 3 + j].kp = fsmStates.passive->kp[j]; // Kp
                    motions->ctrls->joints[i * 3 + j].kd = fsmStates.passive->kd[j]; // Kd
                }
            }
            upStates(); // 初始化控制
            usleep(5000);
            uartLeft.setEnaJoint(uartLeft.JOINT_ALL, true);   // 关节使能
            uartRight.setEnaJoint(uartRight.JOINT_ALL, true); // 关节使能
            std::cout << "[INFO] Joints enable!!! " << std::endl;
        }
        else
        {
            uartLeft.setEnaJoint(uartLeft.JOINT_ALL, false);   // 关节使能
            uartRight.setEnaJoint(uartRight.JOINT_ALL, false); // 关节使能
            std::cout << "[INFO] Joints disable!!! " << std::endl;
        }
    }

    /**
     * @brief 接收遥控手柄信息
     *
     * @param msg
     */
    void callbackJoy(sensor_msgs::msg::Joy::SharedPtr msg)
    {
        JoyCommand cmd = joysticks.getJoystick(msg); // 解析手柄信息

        if (cmd.btnLB && cmd.btnB) // LB + B 阻尼伏地
            states->joys.mode = FsmMode::PASSIVE;
        else if (cmd.btnLB && cmd.btnA) // LB + A 锁定站立/下伏
            states->joys.mode = FsmMode::DOWNFIXED;
        else if (cmd.btnLB && cmd.btnX) // LB + X 自由站立
            states->joys.mode = FsmMode::STANDFREE;
        else if (cmd.btnLB && cmd.btnY) // LB + Y 对角行走
            states->joys.mode = FsmMode::TROTTING;
        else if (cmd.btnLT && cmd.btnB && motions->simulation) // LT + B 摆腿测试
            states->joys.mode = FsmMode::SWING;
        else if (cmd.btnLT && cmd.btnA && motions->simulation) // LT + A 平衡测试
            states->joys.mode = FsmMode::BALANCE;
        else if (cmd.btnLT && cmd.btnX && motions->simulation) // LT + X 踏步测试
            states->joys.mode = FsmMode::STEPPING;
        else if (cmd.btnLT && cmd.btnY && motions->simulation) // LT + Y 基于MPC的对角行走
            states->joys.mode = FsmMode::TROTMPC;
        // else if (cmd.btnLT && cmd.btnY) // LT + Y 基于RL强化学习的行走步态
        //     states->joys.mode = FsmMode::RUNNING;
        else if (cmd.start && !joyPressed) // START
        {
            joyPressed = true;
            enMotor = !enMotor;
            setEnaJoint(enMotor);
        }
        else if (!cmd.start && joyPressed) // START
            joyPressed = false;
        else
        {
            states->joys.mode = FsmMode::NOTHING; // 重置遥控指令
            // 摇杆数据归一化
            if (!motions->automove) // 手动控制
            {
                states->joys.rx = uniformization(-cmd.axesRX, 0.15, 1.0);
                states->joys.ry = uniformization(cmd.axesRY, 0.15, 1.0);

                if (motions->slamEnable) // 建图模式
                {
                    states->joys.lx = uniformization(-cmd.axesLX, 0.0, 0.2);
                    states->joys.ly = uniformization(cmd.axesLY, 0.0, 0.3);
                }
                else
                {
                    states->joys.lx = uniformization(-cmd.axesLX, 0.0, 1.0);
                    states->joys.ly = uniformization(cmd.axesLY, 0.0, 1.0);
                }
            }
        }

        if (motions->twistEnable) // 速控使能状态下
        {
            if ((stateNow->stateMode == FsmMode::TROTTING ||
                 stateNow->stateMode == FsmMode::TROTMPC ||
                 stateNow->stateMode == FsmMode::RUNNING) &&
                cmd.btnX) // X
            {
                motions->automove = true; // 自动模式
                RCLCPP_WARN(node->get_logger(), "---- Auto Control Mode !!! ----");
            }
            else if ((stateNow->stateMode == FsmMode::TROTTING ||
                      stateNow->stateMode == FsmMode::TROTMPC ||
                      stateNow->stateMode == FsmMode::RUNNING) &&
                     cmd.btnB) // B
            {
                motions->automove = false; // 遥控模式
                RCLCPP_WARN(node->get_logger(), "---- Remote Control Mode !!! ----");
            }
        }

        // 行走速度挡位调整
        if ((stateNow->stateMode == FsmMode::TROTTING ||
             stateNow->stateMode == FsmMode::TROTMPC ||
             stateNow->stateMode == FsmMode::RUNNING) &&
            cmd.btnRT) // 低速档
        {
            fsmStates.trotting->velLimitX << -0.5, 0.5; // X轴速度限制：m/s
            fsmStates.trotMpc->velLimitX << -0.5, 0.5;  // X轴速度限制：m/s
        }
        else if ((stateNow->stateMode == FsmMode::TROTTING ||
                  stateNow->stateMode == FsmMode::TROTMPC ||
                  stateNow->stateMode == FsmMode::RUNNING) &&
                 cmd.btnRB) // 高速档
        {
            fsmStates.trotting->velLimitX << -0.7, 1.0; // X轴速度限制：m/s
            fsmStates.trotMpc->velLimitX << -0.7, 1.0;  // X轴速度限制：m/s
        }
    }

    /**
     * @brief 接收键盘信息
     *
     * @param msg
     */
    void callbackKey(std_msgs::msg::String::SharedPtr msg)
    {
        static JoyCommand cmd;
        
        if (msg->data == "1") // LB + B 阻尼伏地
            states->joys.mode = FsmMode::PASSIVE;
        else if (msg->data == "2") // LB + A 锁定站立/下伏
            states->joys.mode = FsmMode::DOWNFIXED;
        else if (msg->data == "3") // LB + X 自由站立
            states->joys.mode = FsmMode::STANDFREE;
        else if (msg->data == "4") // LB + Y 对角行走
            states->joys.mode = FsmMode::TROTTING;
        else if (msg->data == "5" && motions->simulation) // LT + B 摆腿测试
            states->joys.mode = FsmMode::SWING;
        else if (msg->data == "6" && motions->simulation) // LT + A 平衡测试
            states->joys.mode = FsmMode::BALANCE;
        else if (msg->data == "7" && motions->simulation) // LT + X 踏步测试
            states->joys.mode = FsmMode::STEPPING;
        else if (msg->data == "8" && motions->simulation) // LT + Y 基于MPC的对角行走
            states->joys.mode = FsmMode::TROTMPC;
        // else if (msg->data == "9") // LT + Y 基于RL强化学习的行走步态
        //     states->joys.mode = FsmMode::RUNNING;
        else if (msg->data == "0" && !joyPressed) // START
        {
            joyPressed = true;
            enMotor = !enMotor;
            setEnaJoint(enMotor);
        }
        else if (!(msg->data == "0") && joyPressed) // START
            joyPressed = false;

        else if(msg->data == "w")
        {
            cmd.axesLY += 0.1;
        }
        else if(msg->data == "s")
        {
            cmd.axesLY -= 0.1;
        }
        else if(msg->data == "a")
        {
            cmd.axesLX += 0.1;
        }
        else if(msg->data == "d")
        {
            cmd.axesLX -= 0.1;
        }

        else if(msg->data == "i")
        {
            cmd.axesRY += 0.1;
        }
        else if(msg->data == "k")
        {
            cmd.axesRY -= 0.1;
        }
        else if(msg->data == "j")
        {
            cmd.axesRX += 0.1;
        }
        else if(msg->data == "l")
        {
            cmd.axesRX -= 0.1;
        }

        else
        {
            states->joys.mode = FsmMode::NOTHING; // 重置遥控指令
            // 摇杆数据归一化
            if (!motions->automove) // 手动控制
            {
                states->joys.rx = uniformization(-cmd.axesRX, 0.15, 1.0);
                states->joys.ry = uniformization(cmd.axesRY, 0.15, 1.0);

                if (motions->slamEnable) // 建图模式
                {
                    states->joys.lx = uniformization(-cmd.axesLX, 0.0, 0.4);
                    states->joys.ly = uniformization(cmd.axesLY, 0.0, 0.6);
                }
                else
                {
                    states->joys.lx = uniformization(-cmd.axesLX, 0.0, 1.0);
                    states->joys.ly = uniformization(cmd.axesLY, 0.0, 1.0);
                }
            }
        }
    }

    /**
     * @brief 接收IMU数据
     *
     * @param msg
     */
    void callbackImu(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        states->imu.quaternion[0] = msg->orientation.w;
        states->imu.quaternion[1] = msg->orientation.x;
        states->imu.quaternion[2] = msg->orientation.y;
        states->imu.quaternion[3] = msg->orientation.z;
        states->imu.gyroscope[0] = msg->angular_velocity.x;
        states->imu.gyroscope[1] = msg->angular_velocity.y;
        states->imu.gyroscope[2] = msg->angular_velocity.z;
        states->imu.accelerometer[0] = msg->linear_acceleration.x;
        states->imu.accelerometer[1] = msg->linear_acceleration.y;
        states->imu.accelerometer[2] = msg->linear_acceleration.z;
    }

    /**
     * @brief 检索IMU数据
     *
     */
    void getImuData()
    {
        if (motions->simulation) // 仿真
            return;

        // 加速度
        states->imu.accelerometer[0] = uartImu.data.accx;
        states->imu.accelerometer[1] = uartImu.data.accy;
        states->imu.accelerometer[2] = uartImu.data.accz;
        // 角速度
        states->imu.gyroscope[0] = uartImu.data.gyrox;
        states->imu.gyroscope[1] = uartImu.data.gyroy;
        states->imu.gyroscope[2] = uartImu.data.gyroz;
        // 姿态
        tf2::Quaternion quat;
        quat.setRPY(uartImu.data.roll, uartImu.data.pitch, uartImu.data.yaw); // 欧拉角
        states->imu.quaternion[0] = quat.w();                                 // W
        states->imu.quaternion[1] = quat.x();                                 // X
        states->imu.quaternion[2] = quat.y();                                 // Y
        states->imu.quaternion[3] = quat.z();                                 // Z
    }

    /**
     * @brief 接收机器人关节状态
     *
     * @param msg
     */
    void callbackJointState(const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        if (msg->name.size() < 12) // 关节数量错误
            return;

        for (int i = 0; i < (int)msg->name.size(); i++)
        {
            if (i >= 12)
                break;
            int index = -1;
            if (msg->name[i] == "Joint_FL_Hip")
                index = 3;
            else if (msg->name[i] == "Joint_FL_Thigh")
                index = 4;
            else if (msg->name[i] == "Joint_FL_Calf")
                index = 5;
            else if (msg->name[i] == "Joint_FR_Hip")
                index = 0;
            else if (msg->name[i] == "Joint_FR_Thigh")
                index = 1;
            else if (msg->name[i] == "Joint_FR_Calf")
                index = 2;
            else if (msg->name[i] == "Joint_BL_Hip")
                index = 9;
            else if (msg->name[i] == "Joint_BL_Thigh")
                index = 10;
            else if (msg->name[i] == "Joint_BL_Calf")
                index = 11;
            else if (msg->name[i] == "Joint_BR_Hip")
                index = 6;
            else if (msg->name[i] == "Joint_BR_Thigh")
                index = 7;
            else if (msg->name[i] == "Joint_BR_Calf")
                index = 8;

            if (index >= 0)
            {
                states->joints[index].position = msg->position[i]; // 角度
                states->joints[index].velocity = msg->velocity[i]; // 速度
                states->joints[index].torque = msg->effort[i];     // 力矩
            }
        }
    }

    /**
     * @brief 获取机器人关节状态
     *
     */
    void getJointState()
    {
        if (motions->simulation) // 仿真
            return;

        for (int i = 0; i < 3; i++)
        {
            // FR
            states->joints[i].position = uartRight.jointStates[i].position; // 角度
            states->joints[i].velocity = uartRight.jointStates[i].velocity; // 速度
            states->joints[i].torque = uartRight.jointStates[i].torque;     // 力矩
            // FL
            states->joints[i + 3].position = uartLeft.jointStates[i].position; // 角度
            states->joints[i + 3].velocity = uartLeft.jointStates[i].velocity; // 速度
            states->joints[i + 3].torque = uartLeft.jointStates[i].torque;     // 力矩
            // BR
            states->joints[i + 6].position = uartRight.jointStates[i + 3].position; // 角度
            states->joints[i + 6].velocity = uartRight.jointStates[i + 3].velocity; // 速度
            states->joints[i + 6].torque = uartRight.jointStates[i + 3].torque;     // 力矩
            // BL
            states->joints[i + 9].position = uartLeft.jointStates[i + 3].position; // 角度
            states->joints[i + 9].velocity = uartLeft.jointStates[i + 3].velocity; // 速度
            states->joints[i + 9].torque = uartLeft.jointStates[i + 3].torque;     // 力矩
        }

        // 发布关节状态
        static int countJointPub = 0;
        countJointPub++;
        if (countJointPub > 20) // 2ms * 100 = 200ms
        {
            countJointPub = 0;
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
                states->joints[0].position,
                states->joints[1].position,
                states->joints[2].position,
                states->joints[3].position,
                states->joints[4].position,
                states->joints[5].position,
                states->joints[6].position,
                states->joints[7].position,
                states->joints[8].position,
                states->joints[9].position,
                states->joints[10].position,
                states->joints[11].position}; // 关节实际位置
            msgJoints.velocity = {
                states->joints[0].velocity,
                states->joints[1].velocity,
                states->joints[2].velocity,
                states->joints[3].velocity,
                states->joints[4].velocity,
                states->joints[5].velocity,
                states->joints[6].velocity,
                states->joints[7].velocity,
                states->joints[8].velocity,
                states->joints[9].velocity,
                states->joints[10].velocity,
                states->joints[11].velocity}; // 关节实际速度
            msgJoints.effort = {
                states->joints[0].torque,
                states->joints[1].torque,
                states->joints[2].torque,
                states->joints[3].torque,
                states->joints[4].torque,
                states->joints[5].torque,
                states->joints[6].torque,
                states->joints[7].torque,
                states->joints[8].torque,
                states->joints[9].torque,
                states->joints[10].torque,
                states->joints[11].torque}; // 关节实际力矩

            pubJointState->publish(msgJoints);
        }
    }

    /**
     * @brief 切换状态机
     *
     * @param mode 状态机
     * @return
     */
    FSMState *getNextState(FsmMode mode)
    {
        switch (mode)
        {
        case FsmMode::NOTHING:
            return fsmStates.nothing;
        case FsmMode::PASSIVE:
            std::cout << "----- Set Passive Mode! ------" << std::endl;
            return fsmStates.passive;
        case FsmMode::DOWNFIXED:
            std::cout << "----- Set DownFixed Mode! ------" << std::endl;
            return fsmStates.fixedDown;
        case FsmMode::STANDFIXED:
            std::cout << "----- Set StandFixed Mode! ------" << std::endl;
            return fsmStates.fixedStand;
        case FsmMode::STANDFREE:
            std::cout << "----- Set StandFree Mode! ------" << std::endl;
            return fsmStates.freeStand;
        case FsmMode::BALANCE:
            std::cout << "----- Set Balance Mode! ------" << std::endl;
            return fsmStates.balance;
        case FsmMode::SWING:
            std::cout << "----- Set Swing Mode! ------" << std::endl;
            return fsmStates.swing;
        case FsmMode::STEPPING:
            std::cout << "----- Set Stepping Mode! ------" << std::endl;
            return fsmStates.stepping;
        case FsmMode::TROTTING:
            std::cout << "----- Set Trotting Mode! ------" << std::endl;
            return fsmStates.trotting;
        case FsmMode::TROTMPC:
            std::cout << "----- Set MPC' Trot Mode! ------" << std::endl;
            return fsmStates.trotMpc;
        // case FsmMode::RUNNING:
        //     std::cout << "----- Set RL-Running Mode! ------" << std::endl;
        //     return fsmStates.running;
        default:
            return fsmStates.nothing;
        }
    }

    /**
     * @brief 更新机器人状态/控制数据
     *
     */
    void upStates()
    {
        getImuData();    // 获取IMU数据（实机）
        getJointState(); // 获取关节电机数据（实机）

        // JOY
        motions->states->joys = states->joys;

        // MOTOR
        for (int i(0); i < 12; ++i)
        {
            motions->states->joints[i].position = states->joints[i].position;
            motions->states->joints[i].velocity = states->joints[i].velocity;
            motions->states->joints[i].torque = states->joints[i].torque;
        }
        // IMU
        for (int i(0); i < 3; ++i)
        {
            motions->states->imu.quaternion[i] = states->imu.quaternion[i];
            motions->states->imu.accelerometer[i] = states->imu.accelerometer[i];
            motions->states->imu.gyroscope[i] = states->imu.gyroscope[i];
        }
        motions->states->imu.quaternion[3] = states->imu.quaternion[3];

        // 输出控制
        if (motions->simulation) // Gazebo仿真器控制
        {
            std_msgs::msg::Float64MultiArray msgPos; // 角度
            std_msgs::msg::Float64MultiArray msgVel; // 角速度
            std_msgs::msg::Float64MultiArray msgTor; // 扭矩
            std_msgs::msg::Float64MultiArray msgPd;  // PD

            // FL | FR | BL |BR → FR | FL | RR | RL
            for (int i = 0; i < 3; i++) // FL
            {
                msgPos.data.push_back(motions->ctrls->joints[i + 3].position);
                msgVel.data.push_back(motions->ctrls->joints[i + 3].velocity);
                msgTor.data.push_back(motions->ctrls->joints[i + 3].torque);
                msgPd.data.push_back(motions->ctrls->joints[i + 3].kp);
            }
            for (int i = 0; i < 3; i++) // FR
            {
                msgPos.data.push_back(motions->ctrls->joints[i].position);
                msgVel.data.push_back(motions->ctrls->joints[i].velocity);
                msgTor.data.push_back(motions->ctrls->joints[i].torque);
                msgPd.data.push_back(motions->ctrls->joints[i].kp);
            }
            for (int i = 0; i < 3; i++) // BL
            {
                msgPos.data.push_back(motions->ctrls->joints[i + 9].position);
                msgVel.data.push_back(motions->ctrls->joints[i + 9].velocity);
                msgTor.data.push_back(motions->ctrls->joints[i + 9].torque);
                msgPd.data.push_back(motions->ctrls->joints[i + 9].kp);
            }
            for (int i = 0; i < 3; i++) // BR
            {
                msgPos.data.push_back(motions->ctrls->joints[i + 6].position);
                msgVel.data.push_back(motions->ctrls->joints[i + 6].velocity);
                msgTor.data.push_back(motions->ctrls->joints[i + 6].torque);
                msgPd.data.push_back(motions->ctrls->joints[i + 6].kp);
            }
            for (int i(0); i < 3; ++i)
                msgPd.data.push_back(motions->ctrls->joints[i + 3].kd);
            for (int i(0); i < 3; ++i)
                msgPd.data.push_back(motions->ctrls->joints[i].kd);
            for (int i(0); i < 3; ++i)
                msgPd.data.push_back(motions->ctrls->joints[i + 9].kd);
            for (int i(0); i < 3; ++i)
                msgPd.data.push_back(motions->ctrls->joints[i + 6].kd);

            pubPosition->publish(msgPos);
            pubVelocity->publish(msgVel);
            pubTorque->publish(msgTor);
            pubPd->publish(msgPd);
        }
        else // 实机控制
        {
            // 发布机器人控制指令（关节）
            JointPose jointsLeft[6], jointsRight[6]; // 关节姿态信息

            for (int i = 0; i < 3; i++)
            {
                jointsRight[i].position = motions->ctrls->joints[i].position;         // FR
                jointsLeft[i].position = motions->ctrls->joints[i + 3].position;      // FL
                jointsRight[i + 3].position = motions->ctrls->joints[i + 6].position; // BR
                jointsLeft[i + 3].position = motions->ctrls->joints[i + 9].position;  // BL
            }
            for (int i = 0; i < 3; i++)
            {
                jointsRight[i].velocity = motions->ctrls->joints[i].velocity;         // FR
                jointsLeft[i].velocity = motions->ctrls->joints[i + 3].velocity;      // FL
                jointsRight[i + 3].velocity = motions->ctrls->joints[i + 6].velocity; // BR
                jointsLeft[i + 3].velocity = motions->ctrls->joints[i + 9].velocity;  // BL
            }
            for (int i = 0; i < 3; i++)
            {
                jointsRight[i].torque = motions->ctrls->joints[i].torque;         // FR
                jointsLeft[i].torque = motions->ctrls->joints[i + 3].torque;      // FL
                jointsRight[i + 3].torque = motions->ctrls->joints[i + 6].torque; // BR
                jointsLeft[i + 3].torque = motions->ctrls->joints[i + 9].torque;  // BL
            }
            uartLeft.setPoseJoint(jointsLeft);   // 串口通信控制机械臂
            uartRight.setPoseJoint(jointsRight); // 串口通信控制机械臂

            for (int i = 0; i < 3; i++)
            {
                jointsRight[i].kp = motions->ctrls->joints[i].kp;         // FR
                jointsLeft[i].kp = motions->ctrls->joints[i + 3].kp;      // FL
                jointsRight[i + 3].kp = motions->ctrls->joints[i + 6].kp; // BR
                jointsLeft[i + 3].kp = motions->ctrls->joints[i + 9].kp;  // BL

                jointsRight[i].kd = motions->ctrls->joints[i].kd;         // FR
                jointsLeft[i].kd = motions->ctrls->joints[i + 3].kd;      // FL
                jointsRight[i + 3].kd = motions->ctrls->joints[i + 6].kd; // BR
                jointsLeft[i + 3].kd = motions->ctrls->joints[i + 9].kd;  // BL
            }
            uartLeft.setPdJoint(jointsLeft);   // 串口通信控制机械臂
            uartRight.setPdJoint(jointsRight); // 串口通信控制机械臂
        }
    }

    /**
     * @brief 搜索ROS功能包绝对路径
     *
     * @param pkgName 功能包名称
     * @return std::string
     */
    std::string getPkgPath(const std::string pkgName)
    {
        char *amentPrefixPath = std::getenv("AMENT_PREFIX_PATH");
        if (amentPrefixPath == nullptr)
        {
            return "";
        }

        std::istringstream iss(amentPrefixPath);
        std::vector<std::string> paths;
        std::copy(std::istream_iterator<std::string>(iss),
                  std::istream_iterator<std::string>(),
                  std::back_inserter(paths));

        for (const auto &path : paths)
        {
            if (path.find("install") != std::string::npos)
            {
                return path.substr(0, path.find("install")) + "src/" + pkgName; // pkg路径
            }
        }

        return "";
    }

    /**
     * @brief 加载YAML配置文件
     *
     */
    void loadYamlConfig()
    {
        try // 打开YAML文件
        {
            std::string pathYaml = getPkgPath("leaper_control");
            std::ifstream yamls(pathYaml + "/config/motion.yaml");
            if (!yamls)
            {
                std::cerr << "无法打开YAML文件。" << std::endl;
                return;
            }
            YAML::Node config = YAML::Load(yamls); // 加载YAML文件内容
            yamls.close();                         // 关闭文件流

            // 读取YAML文件中的数据
            std::string modeStr = "realbot";
            if (motions->simulation)
                modeStr = "simulation";

            // 绘制图表标志
            plotting = config[modeStr]["plot"].as<bool>();

            // 固定站立/下伏参数
            std::vector<float> kps = config[modeStr]["fixed"]["kp"].as<std::vector<float>>();
            std::vector<float> kds = config[modeStr]["fixed"]["kd"].as<std::vector<float>>();
            if (kps.size() >= 3 && kds.size() >= 3)
            {
                for (int i = 0; i < 3; i++)
                {
                    fsmStates.fixedDown->kp[i] = kps[i];
                    fsmStates.fixedDown->kd[i] = kds[i];
                    fsmStates.fixedStand->kp[i] = kps[i];
                    fsmStates.fixedStand->kd[i] = kds[i];
                }
            }
            // 自由站立
            kps = config[modeStr]["free"]["kp"].as<std::vector<float>>();
            kds = config[modeStr]["free"]["kd"].as<std::vector<float>>();
            if (kps.size() >= 3 && kds.size() >= 3)
            {
                for (int i = 0; i < 3; i++)
                {
                    fsmStates.freeStand->kp[i] = kps[i];
                    fsmStates.freeStand->kd[i] = kds[i];
                }
            }
            // 阻尼伏地参数
            kps = config[modeStr]["passive"]["kp"].as<std::vector<float>>();
            kds = config[modeStr]["passive"]["kd"].as<std::vector<float>>();
            if (kps.size() >= 3 && kds.size() >= 3)
            {
                for (int i = 0; i < 3; i++)
                {
                    fsmStates.passive->kp[i] = kps[i];
                    fsmStates.passive->kd[i] = kds[i];
                }
            }
            // 平衡模式参数
            kps = config[modeStr]["balance"]["kp"].as<std::vector<float>>();
            kds = config[modeStr]["balance"]["kd"].as<std::vector<float>>();
            if (kps.size() >= 3 && kds.size() >= 3)
            {
                for (int i = 0; i < 3; i++)
                {
                    fsmStates.balance->kp[i] = kps[i];
                    fsmStates.balance->kd[i] = kds[i];
                }
            }
            // 摆腿模式参数
            kps = config[modeStr]["swing"]["kp"].as<std::vector<float>>();
            kds = config[modeStr]["swing"]["kd"].as<std::vector<float>>();
            if (kps.size() >= 3 && kds.size() >= 3)
            {
                for (int i = 0; i < 3; i++)
                {
                    fsmStates.swing->kp[i] = kps[i];
                    fsmStates.swing->kd[i] = kds[i];
                }
            }
            // 踏步模式参数
            kps = config[modeStr]["stepping"]["kp"].as<std::vector<float>>();
            kds = config[modeStr]["stepping"]["kd"].as<std::vector<float>>();
            if (kps.size() >= 3 && kds.size() >= 3)
            {
                for (int i = 0; i < 3; i++)
                {
                    fsmStates.stepping->kp[i] = kps[i];
                    fsmStates.stepping->kd[i] = kds[i];
                }
            }
            // 自由行走模式参数
            kps = config[modeStr]["trotting"]["kp_swing"].as<std::vector<float>>();
            kds = config[modeStr]["trotting"]["kd_swing"].as<std::vector<float>>();
            if (kps.size() >= 3 && kds.size() >= 3)
            {
                for (int i = 0; i < 3; i++)
                {
                    fsmStates.trotting->kp_swing[i] = kps[i];
                    fsmStates.trotting->kd_swing[i] = kds[i];
                }
            }
            kps = config[modeStr]["trotting"]["kp_stable"].as<std::vector<float>>();
            kds = config[modeStr]["trotting"]["kd_stable"].as<std::vector<float>>();
            if (kps.size() >= 3 && kds.size() >= 3)
            {
                for (int i = 0; i < 3; i++)
                {
                    fsmStates.trotting->kp_stable[i] = kps[i];
                    fsmStates.trotting->kd_stable[i] = kds[i];
                }
            }

            // 基于MPC的自由行走模式参数
            kps = config[modeStr]["trotmpc"]["kp_swing"].as<std::vector<float>>();
            kds = config[modeStr]["trotmpc"]["kd_swing"].as<std::vector<float>>();
            if (kps.size() >= 3 && kds.size() >= 3)
            {
                for (int i = 0; i < 3; i++)
                {
                    fsmStates.trotMpc->kp_swing[i] = kps[i];
                    fsmStates.trotMpc->kd_swing[i] = kds[i];
                }
            }
            kps = config[modeStr]["trotmpc"]["kp_stable"].as<std::vector<float>>();
            kds = config[modeStr]["trotmpc"]["kd_stable"].as<std::vector<float>>();
            if (kps.size() >= 3 && kds.size() >= 3)
            {
                for (int i = 0; i < 3; i++)
                {
                    fsmStates.trotMpc->kp_stable[i] = kps[i];
                    fsmStates.trotMpc->kd_stable[i] = kds[i];
                }
            }

            std::cout << "----- Loaded Yaml File Succeed!!! -----" << std::endl;
        }
        catch (const YAML::Exception &e)
        {
            std::cerr << "----- Error Loading YAML file: " << e.what() << std::endl;
        }
    }

    /**
     * @brief 发布里程计数据
     *
     */
    void odomPublish()
    {
        if (motions->odomEnable)
        {
            static int countOdomPub = 0;
            countOdomPub++;
            if (countOdomPub >= 10) // 50Hz
            {
                countOdomPub = 0;
                // 使用仿真时间
                rclcpp::Clock sim_time_clock(RCL_ROS_TIME);
                motions->estimator->msgOdom.header.stamp = node->now();
                pubOdom->publish(motions->estimator->msgOdom); // 发布话题
                motions->estimator->tfOdom.header.stamp = motions->estimator->msgOdom.header.stamp;
                if (motions->tfEnable)
                {
                    transOdom->sendTransform(motions->estimator->tfOdom); // 发布TF转换
                }
            }
        }
    }

    /**
     * @brief cmd_vel回调函数(机器人移动控制)
     *
     * @param msg
     */
    void callbackTwist(geometry_msgs::msg::Twist::SharedPtr msg)
    {
        if (motions->automove) // 自控模式
        {
            states->joys.ly = msg->linear.x;   // 前后进速度
            states->joys.lx = -msg->linear.y;  // 平移速度
            states->joys.rx = -msg->angular.z; // 旋转速度
            if (states->joys.ly < 0.2 && states->joys.ly > 0.0)
                states->joys.ly = 0.2;
            else if (states->joys.ly > -0.2 && states->joys.ly < -0.0)
                states->joys.ly = -0.2;
            if (states->joys.rx < 0.2 && states->joys.rx > 0.0)
                states->joys.rx = 0.2;
            else if (states->joys.rx > -0.2 && states->joys.rx < -0.0)
                states->joys.rx = -0.2;
        }
    }

public:
    /**
     * @brief 控制器初始化
     *
     */
    QuadController(const std::shared_ptr<rclcpp::Node> &rosnode, const float frequency)
    {
        node = rosnode; // 传递ROS节点类
        RCLCPP_INFO(node->get_logger(), "---------- aaaaaaaaa Mode !!! ---------");
        motions = new Motions();
        node->declare_parameter<bool>("simulation", true);                   // 声明参数，并设置默认值（如果 launch 未提供）
        motions->simulation = node->get_parameter("simulation").as_bool();   // 是否启动仿真（否则控制实机）
        node->declare_parameter<bool>("odomEnable", false);                  // 声明参数，并设置默认值（如果 launch 未提供）
        motions->odomEnable = node->get_parameter("odomEnable").as_bool();   // 是否启动里程计
        node->declare_parameter<bool>("twistEnable", false);                 // 声明参数，并设置默认值（如果 launch 未提供）
        motions->twistEnable = node->get_parameter("twistEnable").as_bool(); // 是否接收cmd_vel
        node->declare_parameter<bool>("slamEnable", false);
        motions->slamEnable = node->get_parameter("slamEnable").as_bool();
        node->declare_parameter<bool>("keyBoard", false);
        motions->keyBoard = node->get_parameter("keyBoard").as_bool();
        node->declare_parameter<bool>("tfEnable", false);
        motions->tfEnable = node->get_parameter("tfEnable").as_bool();

        motions->dt = 1.0 / frequency; // 0.002s 500hz
        motions->robotModel = new LeaperRobot(motions->simulation);
        motions->waving = new Waving(0.4, 0.45, Vec4(0, 0.5, 0.5, 0)); // Trot
        motions->geneObj();

        if(motions->keyBoard)
        {
            // 订阅键盘数据
            subKey = node->create_subscription<std_msgs::msg::String>(
                "/key", 10, std::bind(&QuadController::callbackKey, this, std::placeholders::_1));
        }
        else
        {
            // 订阅遥控手柄数据
            subJoy = node->create_subscription<sensor_msgs::msg::Joy>(
                "joy", 10, std::bind(&QuadController::callbackJoy, this, std::placeholders::_1));
        }

        if (motions->twistEnable) // 订阅速控话题
            subCmdVel = node->create_subscription<geometry_msgs::msg::Twist>("/cmd_vel", rclcpp::SystemDefaultsQoS(), std::bind(&QuadController::callbackTwist, this, std::placeholders::_1));

        if (motions->odomEnable)
        {
            // 发布里程计话题
            pubOdom = node->create_publisher<nav_msgs::msg::Odometry>("/odom", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local());
            transOdom = std::make_unique<tf2_ros::TransformBroadcaster>(node);
        }

        if (motions->simulation) // 仿真模式
        {
            RCLCPP_INFO(node->get_logger(), "---------- Simulation Mode !!! ---------");
            // 订阅关节状态
            subJointState = node->create_subscription<sensor_msgs::msg::JointState>(
                "/joint_states", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local(),
                std::bind(&QuadController::callbackJointState, this, std::placeholders::_1));

            pubPosition = node->create_publisher<std_msgs::msg::Float64MultiArray>("/sim_position", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local());
            pubVelocity = node->create_publisher<std_msgs::msg::Float64MultiArray>("/sim_velocity", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local());
            pubTorque = node->create_publisher<std_msgs::msg::Float64MultiArray>("/sim_torque", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local());
            pubPd = node->create_publisher<std_msgs::msg::Float64MultiArray>("/sim_pd", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local());

            // 订阅IMU数据
            subImu = node->create_subscription<sensor_msgs::msg::Imu>(
                "/imu_sensor_broadcaster/imu", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local(),
                std::bind(&QuadController::callbackImu, this, std::placeholders::_1));
        }
        else
        {
            RCLCPP_INFO(node->get_logger(), "---------- Real Robot Mode !!! ---------");
            // 创建发布者，用于发布关节状态
            pubJointState = node->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);

            // 腿部串口通信初始化
            if (!uartLeft.init("/dev/ttyLeft", uartLeft.LEG_LEFT) || !uartRight.init("/dev/ttyRight", uartLeft.LEG_RIGHT))
            {
                std::cout << "[ERROR] 腿部串口通信初始化失败!!! " << std::endl;
                return;
            }
            if (!uartImu.init("/dev/ttyImu"))
            {
                std::cout << "[ERROR] IMU串口通信初始化失败!!!" << std::endl;
                return;
            }
        }

        // 创建有限状态机(FSM)列表
        fsmStates.nothing = nullptr;
        fsmStates.passive = new FsmPassive(motions);
        fsmStates.fixedDown = new FsmDownFixed(motions);
        fsmStates.fixedStand = new FsmStandFixed(motions);
        fsmStates.freeStand = new FsmStandFree(motions);
        fsmStates.trotting = new FsmTrotting(motions);
        fsmStates.trotMpc = new FsmTrotMpc(motions);
        // fsmStates.running = new FsmRunning(motions);
        fsmStates.balance = new FsmBalance(motions);
        fsmStates.swing = new FsmSwing(motions);
        fsmStates.stepping = new FsmStepping(motions);
        stateNow = fsmStates.passive;
        stateNow->enter();
        stateNext = stateNow;
        modeNext = stateNow->stateMode; // 设置下一个状态的名称为当前状态的名称

        // 加载YAML配置文件（状态参数初始化）
        loadYamlConfig();

        // 数据可视化
        show = std::make_unique<Showing>(4, 0.05, plotting); // 初始化数据可视化
        show->setLabel(0, "FR");
        show->setLabel(1, "FL");
        show->setLabel(2, "BR");
        show->setLabel(3, "BL");
    };

    ~QuadController()
    {
        if (!motions->simulation) // 实机控制
        {
            uartLeft.setEnaJoint(uartLeft.JOINT_ALL, false);   // 关节失能
            uartRight.setEnaJoint(uartRight.JOINT_ALL, false); // 关节失能
            usleep(1000);
            uartLeft.close();  // 关闭串口
            uartRight.close(); // 关闭串口
            uartImu.close();   // 关闭串口
        }
        show->close(); // 关闭数据图表
        fsmStates.deposes();
        delete motions;
    };

    /**
     * @brief 控制器主循环程序
     *
     */
    void running()
    {
        // 计算控制频率
        // auto timeNow = std::chrono::steady_clock::now();
        // std::chrono::duration<double> timeSpent = timeNow - timeLast;
        // timeLast = timeNow;
        // RCLCPP_INFO(node->get_logger(), "Quad Control Frequency: %f Hz", 1.0 / timeSpent.count());

        // 状态检测
        upStates();                // 更新状态数据
        motions->upWaving();       // 更新步态波形生成器
        motions->estimator->run(); // 更新机器人姿态估计器

        // 跌落保护（机器人z轴的夹角<60度）
        if (motions->states->getRotMat()(2, 2) < 0.5)
            states->joys.mode = FsmMode::PASSIVE;

        // 步态控制
        if (!nextFsm)
        {
            stateNow->run();
            modeNext = stateNow->checkChange();
            if (modeNext != stateNow->stateMode)
            {
                nextFsm = true;
                stateNext = getNextState(modeNext);
            }
        }
        else
        {
            stateNow->exit();
            stateNow = stateNext;
            stateNow->enter();
            nextFsm = false;
            stateNow->run();
        }

        odomPublish(); // 发布里程计数据

        // 数据可视化
        // show->setData(0, motions->estimator->getFootPos(0)(0));
        // show->setData(1, motions->estimator->getFootPos(1)(0));
        // show->setData(2, motions->estimator->getFootPos(2)(0));
        // show->setData(3, motions->estimator->getFootPos(3)(0));
    }
};