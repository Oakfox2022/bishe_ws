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
 * @file standFixed.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief 机器人锁定站立状态
 * @version 0.1
 * @date 2025-04-08
 *
 * @copyright Copyright (c) 2025
 *
 */

#include <iostream>
#include "fsm/standFixed.hpp"

FsmStandFixed::FsmStandFixed(Motions *mot)
    : FSMState(mot, FsmMode::STANDFIXED)
{
}

void FsmStandFixed::enter()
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
        posBegin[i] = robotState->joints[i].position;
    }
    motions->setAllStance();
}

void FsmStandFixed::run()
{
    percent += (float)1.0 / steps;
    percent = percent > 1.0 ? 1.0 : percent;
    for (int j = 0; j < 12; j++)
    {
        robotCtrl->joints[j].position = (1 - percent) * posBegin[j] + percent * posStand[j];
    }

    if (percent >= 1.0) // 机器人站立后
    {
        for (int i = 0; i < 4; i++)
        {
            for (int j = 0; j < 3; j++) // 设置PD参数
            {
                robotCtrl->joints[i * 3 + j].kp = 120; // kp
                robotCtrl->joints[i * 3 + j].kd = 1;   // kd
            }
            robotCtrl->setVelocityZero(i);
            robotCtrl->setTorqueZero(i);
        }
    }
}

void FsmStandFixed::exit()
{
    percent = 0;
}

FsmMode FsmStandFixed::checkChange()
{
    if (percent < 1.0)
        return FsmMode::STANDFIXED;
    else if (robotState->joys.mode == FsmMode::PASSIVE)
        return FsmMode::PASSIVE;
    else if (robotState->joys.mode == FsmMode::DOWNFIXED)
        return FsmMode::DOWNFIXED;
    else if (robotState->joys.mode == FsmMode::STANDFREE)
        return FsmMode::STANDFREE;
    else if (robotState->joys.mode == FsmMode::TROTTING)
        return FsmMode::TROTTING;
    else if (robotState->joys.mode == FsmMode::BALANCE)
        return FsmMode::BALANCE;
    else if (robotState->joys.mode == FsmMode::SWING)
        return FsmMode::SWING;
    else if (robotState->joys.mode == FsmMode::STEPPING)
        return FsmMode::STEPPING;
    else if (robotState->joys.mode == FsmMode::TROTMPC)
        return FsmMode::TROTMPC;
    else if (robotState->joys.mode == FsmMode::RUNNING)
        return FsmMode::RUNNING;
    else
        return FsmMode::STANDFIXED;
}