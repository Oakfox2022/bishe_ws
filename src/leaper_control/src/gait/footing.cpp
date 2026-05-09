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
 * @file footing.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief 足端传感器感知
 * @version 0.1
 * @date 2025-03-06
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "gait/footing.hpp"

Footing::Footing(Motions *mot)
    : estimator(mot->estimator),
      robotState(mot->states),
      robotModel(mot->robotModel)
{
    dtStance = mot->waving->getTstance(); // 触地项周期
    dtSwing = mot->waving->getTswing();   // 摆动周期

    kx = 0.05;   // x方向的增益系数: 0.005
    ky = 0.005;  // y方向的增益系数: 0.005
    kyaw = 0.05; // 偏航角的增益系数: 0.005

    Vec34 feetPosBody = robotModel->getFeetPosIdeal();
    for (int i(0); i < 4; ++i)
    {
        // 每个脚相对于机体的半径和初始角度
        feetRadius(i) = sqrt(pow(feetPosBody(0, i), 2) + pow(feetPosBody(1, i), 2));
        feetInitAngle(i) = atan2(feetPosBody(1, i), feetPosBody(0, i));
    }
}

Footing::~Footing() {}

/**
 * @brief 计算指定脚的位置
 *
 * @param leg 脚的索引
 * @param vxyGoalGlobal 全局坐标系下的目标 xy 速度
 * @param dYawGoal 全局坐标系下的目标偏航角变化
 * @param phase 当前的相位
 * @return Vec3 计算得到的脚的位置
 */
Vec3 Footing::calFootPos(int leg, Vec2 vxyGoalGlobal, float dYawGoal, float phase)
{
    bodyVelGlobal = estimator->getVelocity();
    bodyWGlobal = robotState->getGyroGlobal();

    nextStep(0) = bodyVelGlobal(0) * (1 - phase) * dtSwing + bodyVelGlobal(0) * dtStance / 2 + kx * (bodyVelGlobal(0) - vxyGoalGlobal(0));
    nextStep(1) = bodyVelGlobal(1) * (1 - phase) * dtSwing + bodyVelGlobal(1) * dtStance / 2 + ky * (bodyVelGlobal(1) - vxyGoalGlobal(1));
    nextStep(2) = 0;

    yaw = robotState->getYaw();
    dYaw = robotState->getDYaw();
    nextYaw = dYaw * (1 - phase) * dtSwing + dYaw * dtStance / 2 + kyaw * (dYawGoal - dYaw);

    nextStep(0) += feetRadius(leg) * cos(yaw + feetInitAngle(leg) + nextYaw);
    nextStep(1) += feetRadius(leg) * sin(yaw + feetInitAngle(leg) + nextYaw);

    footPos = estimator->getPosition() + nextStep;
    footPos(2) = 0.0;

    return footPos;
}

// Vec3 Footing::calFootPos(int leg, Vec2 vxyGoalGlobal, float dYawGoal, float phase)
// {
//     RotMat rotMatB2G = rotz(robotState->getYaw());
//     auto rotMatG2B = rotMatB2G.transpose();
//     bodyVelGlobal = estimator->getVelocity();
//     Vec3 bodyVelBody = rotMatG2B * bodyVelGlobal;
//     Vec3 vxyGoalBody = rotMatG2B * Vec3{vxyGoalGlobal(0), vxyGoalGlobal(1), 0.0};

//     nextStep(0) = bodyVelBody(0) * (1 - phase) * dtSwing +
//                   bodyVelBody(0) * dtStance / 2 + kx * (bodyVelBody(0) - vxyGoalBody(0));
//     nextStep(1) = bodyVelBody(1) * (1 - phase) * dtSwing +
//                   bodyVelBody(1) * dtStance / 2 + ky * (bodyVelBody(1) - vxyGoalBody(1));
//     nextStep(2) = 0;

//     dYaw = robotState->getDYaw();
//     nextYaw = dYaw * (1 - phase) * dtSwing + dYaw * dtStance / 2 + kyaw * (dYaw - dYawGoal);

//     nextStep(0) += feetRadius(leg) * cos(feetInitAngle(leg) + nextYaw);
//     nextStep(1) += feetRadius(leg) * sin(feetInitAngle(leg) + nextYaw);
//     nextStep = rotMatB2G * nextStep;

//     footPos = estimator->getPosition() + nextStep;
//     footPos(2) = 0.0;

//     return footPos;
// }