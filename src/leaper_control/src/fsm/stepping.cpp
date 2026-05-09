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

#include "fsm/stepping.hpp"

FsmStepping::FsmStepping(Motions *mot)
    : FSMState(mot, FsmMode::STEPPING),
      estimator(mot->estimator),
      robotModel(mot->robotModel),
      balancing(mot->balance),
      contacts(mot->contact),
      phaseLegs(mot->phase)
{
    gaitHeight = 0.05;                          // 步态高度: 0.05
    kpp = Vec3(70, 70, 70).asDiagonal();        // 位置比例增益: 70, 70, 70
    kdp = Vec3(10, 10, 10).asDiagonal();        // 速度比例增益: 10, 10, 10
    kpw = Vec3(600, 600, 600).asDiagonal();     // 偏航角比例增益: 600, 600, 600
    kdw = Vec3(10, 10, 10).asDiagonal();        // 偏航角速度比例增益: 70, 70, 70
    kpSwing = Vec3(600, 600, 200).asDiagonal(); // 摆动阶段位置比例增益: 400, 400, 400
    kdSwing = Vec3(20, 20, 5).asDiagonal();     // 摆动阶段速度比例增益: 10, 10, 10
}

void FsmStepping::enter()
{
    robotState->joys.mode = FsmMode::NOTHING; // 重置遥控指令
    pcd = estimator->getPosition();
    rd = robotState->getRotMat();
    posFeetGlobalInit = estimator->getFeetPos();
    posFeetGlobalGoal = posFeetGlobalInit;
    motions->setStartWave();
}

void FsmStepping::run()
{
    // [01]状态感知
    posBody = estimator->getPosition();
    velBody = estimator->getVelocity();
    rotMatB2G = robotState->getRotMat();
    rotMatG2B = rotMatB2G.transpose();
    for (int i(0); i < 4; ++i)
    {
        if ((*contacts)(i) == 0)
        {
            posFeetGlobalGoal(2, i) = posFeetGlobalInit(2, i) + (1 - cos((*phaseLegs)(i) * 2 * M_PI)) * gaitHeight;
            velFeetGlobalGoal(2, i) = sin((*phaseLegs)(i) * 2 * M_PI) * 2 * M_PI * gaitHeight;
        }
    }

    getTorques(); // 计算关节力矩

    // 设置PD参数
    for (int i = 0; i < 4; i++)
    {
        for (int j = 0; j < 3; j++)
        {
            robotCtrl->joints[i * 3 + j].kp = kp[j]; // kp
            robotCtrl->joints[i * 3 + j].kd = kd[j]; // kd
        }
    }
    robotCtrl->setTorques(torques);
}

void FsmStepping::exit()
{
    motions->setAllSwing();
}

FsmMode FsmStepping::checkChange()
{
    if (robotState->joys.mode == FsmMode::PASSIVE)
        return FsmMode::PASSIVE;
    else if (robotState->joys.mode == FsmMode::DOWNFIXED)
        return FsmMode::STANDFIXED;
    else
        return FsmMode::STEPPING;
}

void FsmStepping::getTorques()
{
    ddPcd = kpp * (pcd - posBody) + kdp * (Vec3(0, 0, 0) - velBody);
    dWbd = kpw * rotMatToExp(rd * rotMatG2B) + kdw * (Vec3(0, 0, 0) - robotState->getGyroGlobal());

    posFeet2BGlobal = estimator->getPosFeet2BGlobal();
    forceFeetGlobal = -balancing->calF(ddPcd, dWbd, rotMatB2G, posFeet2BGlobal, *contacts);

    posFeetGlobal = estimator->getFeetPos();
    velFeetGlobal = estimator->getFeetVel();

    for (int i(0); i < 4; ++i)
    {
        if ((*contacts)(i) == 0)
        {
            forceFeetGlobal.col(i) =
                kpSwing * (posFeetGlobalGoal.col(i) - posFeetGlobal.col(i)) +
                kdSwing * (velFeetGlobalGoal.col(i) - velFeetGlobal.col(i));
        }
    }

    Vec34 forceFeetBody = rotMatG2B * forceFeetGlobal;
    Vec12 positions = vec34ToVec12(robotState->getPositions());
    torques = robotModel->getTau(positions, forceFeetBody);
}