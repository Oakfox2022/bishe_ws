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
 * @file standFree.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief 自由站立状态
 * @version 0.1
 * @date 2025-03-06
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "fsm/standFree.hpp"

FsmStandFree::FsmStandFree(Motions *mot)
    : FSMState(mot, FsmMode::STANDFREE)
{
    rollLimit << -0.35, 0.35;   // 横滚角限制：rad
    pitchLimit << -0.25, 0.25;  // 俯仰角限制：rad
    yawLimitY << -0.35, 0.35;   // 偏航角限制：rad
    heightLimit << -0.04, 0.04; // 高度限制：m
}

void FsmStandFree::enter()
{
    robotState->joys.mode = FsmMode::NOTHING; // 重置遥控指令
    for (int i = 0; i < 4; i++)
    {
        for (int j = 0; j < 3; j++) // 设置PD参数
        {
            robotCtrl->joints[i * 3 + j].kp = kp[j]; // kp
            robotCtrl->joints[i * 3 + j].kd = kd[j]; // kd
        }
        robotCtrl->setVelocityZero(i);
        robotCtrl->setTorqueZero(i);
    }

    for (int i = 0; i < 12; i++)
    {
        robotCtrl->joints[i].position = robotState->joints[i].position;
    }
    initVecOX = motions->robotModel->getX(*robotState);
    initVecXP = motions->robotModel->getVecXP(*robotState);
    motions->setAllStance();
}

void FsmStandFree::run()
{
    joys = robotState->joys;

    Vec34 vecOP = getVecOP(limitations(joys.lx, rollLimit(0), rollLimit(1)),
                           limitations(joys.ly, pitchLimit(0), pitchLimit(1)),
                           -limitations(joys.rx, yawLimitY(0), yawLimitY(1)),
                           limitations(joys.ry, heightLimit(0), heightLimit(1)));

    Vec12 positions = motions->robotModel->getPositions(vecOP, FrameType::BODY);
    robotCtrl->setPositions(positions);
}

void FsmStandFree::exit() {}

FsmMode FsmStandFree::checkChange()
{
    if (robotState->joys.mode == FsmMode::DOWNFIXED)
        return FsmMode::STANDFIXED;
    else if (robotState->joys.mode == FsmMode::PASSIVE)
        return FsmMode::PASSIVE;
    else if (robotState->joys.mode == FsmMode::TROTTING)
        return FsmMode::TROTTING;
    else
        return FsmMode::STANDFREE;
}

Vec34 FsmStandFree::getVecOP(float row, float pitch, float yaw, float height)
{
    Vec3 vecXO = -initVecOX;
    vecXO(2) += height;

    RotMat rotM = rpyToRotMat(row, pitch, yaw);
    HomoMat Tsb = homoMatrix(vecXO, rotM);
    HomoMat Tbs = homoMatrixInverse(Tsb);

    Vec4 tempVec4;
    Vec34 vecOP;
    for (int i(0); i < 4; ++i)
    {
        tempVec4 = Tbs * homoVec(initVecXP.col(i));
        vecOP.col(i) = noHomoVec(tempVec4);
    }

    return vecOP;
}
