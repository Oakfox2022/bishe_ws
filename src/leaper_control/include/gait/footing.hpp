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
 * @file footing.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief 足端传感器感知
 * @version 0.1
 * @date 2025-03-06
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "utils/motion.hpp"
#include "utils/state.hpp"

class Footing
{
public:
    Footing(Motions *mot);
    ~Footing();
    Vec3 calFootPos(int leg, Vec2 vxyGoalGlobal, float dYawGoal, float phase);

private:
    Estimator *estimator;
    RobotState *robotState;
    QuadRobot *robotModel;

    Vec3 nextStep, footPos;
    Vec3 bodyVelGlobal; // linear velocity
    Vec3 bodyAccGlobal; // linear accelerator
    Vec3 bodyWGlobal;   // angular velocity

    Vec4 feetRadius, feetInitAngle;
    float yaw, dYaw, nextYaw;
    float dtStance, dtSwing;
    float kx, ky, kyaw;
};
