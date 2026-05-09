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
 * @file quadrobot.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief 四足机器人控制器
 * @version 0.1
 * @date 2025-03-06
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "robot/quadrobot.hpp"
#include <iostream>

Vec3 QuadRobot::getX(RobotState &state)
{
    return getFootPosition(state, 0, FrameType::BODY);
}

Vec34 QuadRobot::getVecXP(RobotState &state)
{
    Vec3 x = getX(state);
    Vec34 vecXP, qLegs;
    qLegs = state.getPositions();

    for (int i(0); i < 4; ++i)
        vecXP.col(i) = legKines[i]->calcPEe2B(qLegs.col(i)) - x;

    return vecXP;
}

// Inverse Kinematics
Vec12 QuadRobot::getPositions(const Vec34 &vecP, FrameType frame)
{
    Vec12 positions;
    for (int i(0); i < 4; ++i)
        positions.segment(3 * i, 3) = legKines[i]->calcQ(vecP.col(i), frame);

    return positions;
}

Vec12 QuadRobot::getVelocities(const Vec34 &pos, const Vec34 &vel, FrameType frame)
{
    Vec12 qd;
    for (int i(0); i < 4; ++i)
        qd.segment(3 * i, 3) = legKines[i]->calcQd(pos.col(i), vel.col(i), frame);

    return qd;
}

Vec12 QuadRobot::getTau(const Vec12 &positions, const Vec34 feetForce)
{
    Vec12 tau;
    for (int i(0); i < 4; ++i)
        tau.segment(3 * i, 3) = legKines[i]->calcTau(positions.segment(3 * i, 3), feetForce.col(i));

    return tau;
}

// Forward Kinematics
Vec3 QuadRobot::getFootPosition(RobotState &state, int id, FrameType frame)
{
    Vec34 qLegs = state.getPositions();

    if (frame == FrameType::BODY)
        return legKines[id]->calcPEe2B(qLegs.col(id));
    else if (frame == FrameType::HIP)
        return legKines[id]->calcPEe2H(qLegs.col(id));
    else
    {
        std::cout << "[ERROR] The frame of function: getFootPosition can only be BODY or HIP." << std::endl;
        exit(-1);
    }
}

// Forward derivative Kinematics
Vec3 QuadRobot::getFootVelocity(RobotState &state, int id)
{
    Vec34 qLegs = state.getPositions();
    Vec34 qdLegs = state.getVelocities();
    return legKines[id]->calcVEe(qLegs.col(id), qdLegs.col(id));
}

// Forward Kinematics
Vec34 QuadRobot::getFeet2BPositions(RobotState &state, FrameType frame)
{
    Vec34 feetPos;
    if (frame == FrameType::GLOBAL)
    {
        for (int i(0); i < 4; ++i)
            feetPos.col(i) = getFootPosition(state, i, FrameType::BODY);

        feetPos = state.getRotMat() * feetPos;
    }
    else if ((frame == FrameType::BODY) || (frame == FrameType::HIP))
    {
        for (int i(0); i < 4; ++i)
            feetPos.col(i) = getFootPosition(state, i, frame);
    }
    else
    {
        std::cout << "[ERROR] Frame error of function getFeet2BPositions" << std::endl;
        exit(-1);
    }
    return feetPos;
}

Vec34 QuadRobot::getFeet2BVelocities(RobotState &state, FrameType frame)
{
    Vec34 feetVel;
    for (int i(0); i < 4; ++i)
        feetVel.col(i) = getFootVelocity(state, i);

    if (frame == FrameType::GLOBAL)
    {
        Vec34 feetPos = getFeet2BPositions(state, FrameType::BODY);
        feetVel += skew(state.getGyro()) * feetPos;
        return state.getRotMat() * feetVel;
    }
    else if ((frame == FrameType::BODY) || (frame == FrameType::HIP))
    {
        return feetVel;
    }
    else
    {
        std::cout << "[ERROR] Frame error of function getFeet2BVelocities" << std::endl;
        exit(-1);
    }
}

Mat3 QuadRobot::getJaco(RobotState &state, int leg)
{
    return legKines[leg]->calcJaco(state.getPositions().col(leg));
}

LeaperRobot::LeaperRobot(bool sim)
{
    // Leaper
    legKines[0] = new Legs(0, 0.1118, 0.234, 0.2216, Vec3(0.2415, -0.055, 0));  // FR
    legKines[1] = new Legs(1, 0.1118, 0.234, 0.2216, Vec3(0.2415, 0.055, 0));   // FL
    legKines[2] = new Legs(2, 0.1118, 0.234, 0.2216, Vec3(-0.2415, -0.055, 0)); // BR
    legKines[3] = new Legs(3, 0.1118, 0.234, 0.2216, Vec3(-0.2415, 0.055, 0));  // BL

    // 机器人在正常站立状态下的4条腿足端在机体坐标系下的位置
    if (sim) // 仿真状态
    {
        feetPosNormalStand << 0.2415, 0.2415, -0.2415, -0.2415, // x：FR FL BR BL  0.2415
            -0.1668, 0.1668, -0.1668, 0.1668,                   // y：FR FL BR BL  0.1668
            -0.3205, -0.3205, -0.3205, -0.3205;                 // z：FR FL BR BL  0.3505
        robotPcb << 0.0, 0.0, 0.0;                              // 姿态角: Pitch, Yaw, Roll
        robotMass = 24.85;                                      // 机器人质量：24.855Kg
    }
    else
    {
        feetPosNormalStand << 0.2715, 0.2715, -0.2715, -0.2715, // x：FR FL BR BL  0.2415
            -0.1668, 0.1668, -0.1668, 0.1668,                   // y：FR FL BR BL  0.1668
            -0.2805, -0.2805, -0.2805, -0.2805;                 // z：FR FL BR BL  0.3505
        robotPcb << 0.05, 0.0, 0.0;                             // 姿态角: Pitch, Yaw, Roll
        robotMass = 24.85;                                      // 机器人质量：24.85Kg
    }

    // Roll,Pitch,Yaw的转动惯量：0.0786, 0.24575, 0.2717
    robotIb = Vec3(0.0786, 0.24575, 0.2717).asDiagonal(); // 机器人转动惯量矩阵(kg·m²/Ixx, Iyy, Izz)
}
