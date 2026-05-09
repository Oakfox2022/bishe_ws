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
 * @file state.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief 机器人状态信息
 * @version 0.1
 * @date 2025-04-08
 *
 * @copyright Copyright (c) 2025
 *
 */

#include <iostream>
#include "utils/mathTypes.hpp"
#include "utils/mathTools.hpp"
#include "utils/mybot.hpp"

/**
 * @brief 关节电机数据
 *
 */
struct Joints
{
    float position; // 角度：rad
    float velocity; // 速度：rad/s
    float torque;   // 力矩：N/m
    float kp;       // PD参数
    float kd;       // PD参数

    Joints()
    {
        position = 0.0;
        velocity = 0.0;
        torque = 0.0;
        kp = 0.0;
        kd = 0.0;
    }
};

/**
 * @brief IMU数据
 *
 */
struct IMU
{
    float quaternion[4];    // 姿态四元数：w, x, y, z
    float gyroscope[3];     // 角速度（rad/s）：x, y, z
    float accelerometer[3]; // 加速度m/s2： x, y, z

    IMU()
    {
        for (int i = 0; i < 3; i++)
        {
            quaternion[i] = 0.0;
            gyroscope[i] = 0.0;
            accelerometer[i] = 0.0;
        }
        quaternion[3] = 0.0;
    }

    RotMat getRotMat()
    {
        Quat quat;
        quat << quaternion[0], quaternion[1], quaternion[2], quaternion[3];
        return quatToRotMat(quat);
    }

    Quat getQuat()
    {
        Quat quat;
        quat << quaternion[0], quaternion[1], quaternion[2], quaternion[3];
        return quat;
    }

    Vec3 getAcc()
    {
        Vec3 acc;
        acc << accelerometer[0], accelerometer[1], accelerometer[2];
        return acc;
    }

    Vec3 getGyro()
    {
        Vec3 gyro;
        gyro << gyroscope[0], gyroscope[1], gyroscope[2];
        return gyro;
    }
};

/**
 * @brief 遥控指令
 *
 */
struct Joys
{
    float lx;     // 左摇杆x轴
    float ly;     // 左摇杆y轴
    float rx;     // 右摇杆x轴
    float ry;     // 右摇杆y轴
    FsmMode mode; // 机器人步态模式
    Joys()
    {
        setZero();
    }
    void setZero()
    {
        lx = 0.0;
        ly = 0.0;
        rx = 0.0;
        ry = 0.0;
        mode = FsmMode::NOTHING;
    }
};

/**
 * @brief 机器人状态信息集合
 *
 */
struct RobotState
{
    IMU imu;
    Joints joints[12];
    Joys joys;

    /**
     * @brief 获取机器人关节位置
     *
     * @return Vec34
     */
    Vec34 getPositions()
    {
        Vec34 qLegs;
        for (int i(0); i < 4; ++i)
        {
            qLegs.col(i)(0) = joints[3 * i].position;
            qLegs.col(i)(1) = joints[3 * i + 1].position;
            qLegs.col(i)(2) = joints[3 * i + 2].position;
        }
        return qLegs;
    }

    /**
     * @brief 获取机器人关节速度
     *
     * @return Vec34
     */
    Vec34 getVelocities()
    {
        Vec34 qdLegs;
        for (int i(0); i < 4; ++i)
        {
            qdLegs.col(i)(0) = joints[3 * i].velocity;
            qdLegs.col(i)(1) = joints[3 * i + 1].velocity;
            qdLegs.col(i)(2) = joints[3 * i + 2].velocity;
        }
        return qdLegs;
    }

    RotMat getRotMat()
    {
        return imu.getRotMat();
    }

    Vec3 getAcc()
    {
        return imu.getAcc();
    }

    Vec3 getGyro()
    {
        return imu.getGyro();
    }

    Vec3 getAccGlobal()
    {
        return getRotMat() * getAcc();
    }

    Vec3 getGyroGlobal()
    {
        return getRotMat() * getGyro();
    }

    double getYaw()
    {
        return rotMatToRPY(getRotMat())(2);
    }

    double getDYaw()
    {
        return getGyroGlobal()(2);
    }

    void setPositions(Vec12 positions)
    {
        for (int i(0); i < 12; ++i)
            joints[i].position = positions(i);
    }

    Vec3 getRPYD()
    {
        return getGyroGlobal();
    }

    Vec3 quatToRPY()
    {
        Quat QUA = imu.getQuat();
        double as = std::min(-2. * (QUA[1] * QUA[3] - QUA[0] * QUA[2]), .99999);
        Vec3 RPY_END;
        RPY_END(2) =
            std::atan2(2 * (QUA[1] * QUA[2] + QUA[0] * QUA[3]), QUA[0] * QUA[0] + QUA[1] * QUA[1] - QUA[2] * QUA[2] - QUA[3] * QUA[3]);
        RPY_END(1) = std::asin(as);
        RPY_END(0) = std::atan2(2 * (QUA[2] * QUA[3] + QUA[0] * QUA[1]), QUA[0] * QUA[0] - QUA[1] * QUA[1] - QUA[2] * QUA[2] + QUA[3] * QUA[3]);

        return RPY_END;
    }
};

//------------------------------------ CMD -----------------------------------

struct RobotCtrl
{
    Joints joints[12]; // 12组关节电机状态

    void setPositions(Vec12 positions)
    {
        for (int i(0); i < 12; ++i)
            joints[i].position = positions(i);
    }
    void setPositions(int leg, Vec3 positions)
    {
        joints[leg * 3 + 0].position = positions(0);
        joints[leg * 3 + 1].position = positions(1);
        joints[leg * 3 + 2].position = positions(2);
    }
    void setVelocities(Vec12 qd)
    {
        for (int i(0); i < 12; ++i)
            joints[i].velocity = qd(i);
    }
    void setVelocities(int leg, Vec3 qdi)
    {
        joints[leg * 3 + 0].velocity = qdi(0);
        joints[leg * 3 + 1].velocity = qdi(1);
        joints[leg * 3 + 2].velocity = qdi(2);
    }
    void setVelocityZero(int leg)
    {
        joints[leg * 3 + 0].velocity = 0.0;
        joints[leg * 3 + 1].velocity = 0.0;
        joints[leg * 3 + 2].velocity = 0.0;
    }
    void setVelocityZero()
    {
        for (int i(0); i < 4; ++i)
            setVelocityZero(i);
    }
    void setTorques(Vec12 torques, Vec2 torqueLimit = Vec2(-50, 50))
    {
        for (int i(0); i < 12; ++i)
        {
            if (std::isnan(torques(i)))
            {
                printf("[ERROR] The setTorques function meets Nan\n");
            }
            joints[i].torque = saturation(torques(i), torqueLimit);
        }
    }
    void setTorqueZero(int leg)
    {
        joints[leg * 3 + 0].torque = 0;
        joints[leg * 3 + 1].torque = 0;
        joints[leg * 3 + 2].torque = 0;
    }
};
