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
 * @file trotting.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief 自由行走状态
 * @version 0.1
 * @date 2025-03-06
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "fsm/fsm.hpp"
#include "gait/gaiting.hpp"
#include "ctrl/balance.hpp"

class FsmTrotting : public FSMState
{
public:
    FsmTrotting(Motions *mot);
    ~FsmTrotting();
    void enter();
    void run();
    void exit();
    virtual FsmMode checkChange();
    float kp_swing[3] = {3.0, 3.0, 3.0};  // 摆动项PD参数（Hip/Thigh/Calf）
    float kd_swing[3] = {2.0, 2.0, 2.0};  // 摆动项PD参数（Hip/Thigh/Calf）
    float kp_stable[3] = {0.8, 0.8, 0.8}; // 稳态PD参数（Hip/Thigh/Calf）
    float kd_stable[3] = {0.8, 0.8, 0.8}; // 稳态PD参数（Hip/Thigh/Calf）
    Vec2 velLimitX;                       // X轴速度限制：m/s

private:
    void getTorques();
    void getPosVel();
    void calcBalanceKp();
    bool checkStepOrNot();

    Estimator *estimator;
    Vec4 *phaseLegs;
    VecInt4 *contacts;
    QuadRobot *robotModel;
    Balancing *balancing;
    Gaiting *gaiting;

    // Rob State
    Vec3 posBody, velBody;
    Vec34 posFeetGlobal, velFeetGlobal;
    Vec34 posFeet2BGlobal;
    RotMat rotMatB2G, rotMatG2B;

    // Robot command
    Vec3 pcd;
    Vec3 velSetting, velCmdBody, velCmdPast;
    double yawCmd, dYawCmd, dYawCmdPast;
    Vec3 angSetting;
    Vec34 posFeetGoal, velFeetGoal;
    Vec34 posFeet2BGoal, velFeet2BGoal;
    RotMat rdYaw;
    Vec3 ddPcd, dWbd;
    Vec34 forceFeetGlobal, forceFeetBody;
    Vec34 positions, velocities;
    Vec12 torques;

    // Control Parameters
    double gaitHeight;
    Vec3 errorPos, errorVel;
    Mat3 kpp, kdp, kdw;
    double kpw;
    Mat3 kpSwing, kdSwing;
    Vec2 velLimitY, angularLimit;
};
