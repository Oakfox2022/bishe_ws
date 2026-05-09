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
 * @file passive.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief 阻尼伏地状态
 * @version 0.1
 * @date 2025-03-06
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "fsm/passive.hpp"

FsmPassive::FsmPassive(Motions *mot)
    : FSMState(mot, FsmMode::PASSIVE)
{
}

void FsmPassive::enter()
{
    robotState->joys.mode = FsmMode::NOTHING; // 重置遥控指令
    for (int i = 0; i < 12; i++)
    {
        robotCtrl->joints[i].position = 0;
        robotCtrl->joints[i].velocity = 0;
        robotCtrl->joints[i].torque = 0;
    }

    // 设置PD参数
    for (int i = 0; i < 4; i++)
    {
        for (int j = 0; j < 3; j++)
        {
            robotCtrl->joints[i * 3 + j].kp = kp[j]; // kp
            robotCtrl->joints[i * 3 + j].kd = kd[j]; // kd
        }
    }

    motions->setAllSwing();
}

void FsmPassive::run() {}

void FsmPassive::exit() {}

FsmMode FsmPassive::checkChange()
{
    if (robotState->joys.mode == FsmMode::DOWNFIXED)
        return FsmMode::DOWNFIXED;
    else
        return FsmMode::PASSIVE;
}