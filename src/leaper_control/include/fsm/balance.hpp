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
 * @file balance.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief 机器人平衡（测试）状态
 * @version 0.1
 * @date 2025-03-06
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "fsm/fsm.hpp"

class FsmBalance : public FSMState
{
public:
    FsmBalance(Motions *mot);
    ~FsmBalance() {}
    void enter();
    void run();
    void exit();
    FsmMode checkChange();
    float kp[3] = {0.8, 0.8, 0.8}; // PD参数（Hip/Thigh/Calf）
    float kd[3] = {0.8, 0.8, 0.8}; // PD参数（Hip/Thigh/Calf）

private:
    void calcTau();

    Estimator *estimator;
    QuadRobot *robotModel;
    Balancing *balancing;
    VecInt4 *contacts;

    RotMat rd, rdInit;
    Vec3 pcd, pcdInit;
    double kpw;
    Mat3 kpp, kpd, kdw;
    Vec3 ddPcd, dWbd;

    Vec12 positions, torques;
    Vec3 posBody, velBody;
    RotMat rotMatB2G, rotMatG2B;
    Vec34 posFeet2BGlobal, forceFeetGlobal, forceFeetBody;
    Vec2 velLimitX, velLimitY, velLimitZ, angularLimit;
};
