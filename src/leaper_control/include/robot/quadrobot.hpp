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
 * @file quadrobot.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief 四足机器人控制器
 * @version 0.1
 * @date 2025-03-06
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "robot/legs.hpp"
#include "utils/state.hpp"

class QuadRobot
{
public:
    QuadRobot() {};
    ~QuadRobot() {}

    Vec3 getX(RobotState &state);
    Vec34 getVecXP(RobotState &state);

    // 逆向运动学解算：IK(Body/Hip)
    Vec12 getPositions(const Vec34 &feetPosition, FrameType frame);
    Vec12 getVelocities(const Vec34 &feetPosition, const Vec34 &feetVelocity, FrameType frame);
    Vec12 getTau(const Vec12 &positions, const Vec34 feetForce);

    // 正向运动学解算：FK
    Vec3 getFootPosition(RobotState &state, int id, FrameType frame);
    Vec3 getFootVelocity(RobotState &state, int id);
    Vec34 getFeet2BPositions(RobotState &state, FrameType frame);
    Vec34 getFeet2BVelocities(RobotState &state, FrameType frame);

    Mat3 getJaco(RobotState &state, int leg);
    Vec34 getFeetPosIdeal() { return feetPosNormalStand; }
    double getRobMass() { return robotMass; }
    Vec3 getPcb() { return robotPcb; }
    Mat3 getRobInertial() { return robotIb; }

protected:
    Legs *legKines[4];
    Vec34 feetPosNormalStand;
    double robotMass; // 机器人质量Kg
    Vec3 robotPcb;
    Mat3 robotIb;
};

class LeaperRobot : public QuadRobot
{
public:
    LeaperRobot(bool sim);
    ~LeaperRobot() {};
};

