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
 * @file stepping.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief 踏步测试
 * @version 0.1
 * @date 2025-03-06
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "fsm/fsm.hpp"

class FsmStepping : public FSMState
{
public:
    FsmStepping(Motions *mot);
    ~FsmStepping() {}
    void enter();
    void run();
    void exit();
    FsmMode checkChange();
    float kp[3] = {0.0, 0.0, 0.0}; // PD参数（Hip/Thigh/Calf）
    float kd[3] = {0.0, 0.0, 0.0}; // PD参数（Hip/Thigh/Calf）

private:
    void getTorques();

    float gaitHeight;
    Estimator *estimator;
    QuadRobot *robotModel;
    Balancing *balancing;
    VecInt4 *contacts;
    Vec4 *phaseLegs;

    RotMat rd;
    Vec3 pcd;
    Mat3 kpp, kpw, kdp, kdw;
    Mat3 kpSwing, kdSwing;
    Vec3 ddPcd, dWbd;

    Vec12 torques;
    Vec3 posBody, velBody;
    RotMat rotMatB2G, rotMatG2B;
    Vec34 posFeet2BGlobal;
    Vec34 posFeetGlobalInit, posFeetGlobalGoal, velFeetGlobalGoal;
    Vec34 posFeetGlobal, velFeetGlobal, forceFeetGlobal;
};
