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
 * @file fsm.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief 有限状态机状态基类
 * @version 0.1
 * @date 2025-03-06
 *
 * @copyright Copyright (c) 2025
 *
 */

#include <string>
#include <iostream>
#include <unistd.h>
#include "utils/motion.hpp"
#include "utils/state.hpp"
#include "utils/mybot.hpp"
#include "utils/mathTools.hpp"
#include "utils/mathTypes.hpp"

class FSMState
{
public:
    FSMState(Motions *mot, FsmMode mode)
        : stateMode(mode),
          motions(mot)

    {
        robotCtrl = motions->ctrls;
        robotState = motions->states;
    }
    virtual ~FSMState() = default;
    virtual void enter() = 0;
    virtual void run() = 0;
    virtual void exit() = 0;
    virtual FsmMode checkChange() { return FsmMode::NOTHING; }
    FsmMode stateMode;

protected:
    Motions *motions;
    FsmMode _nextStateName;
    RobotCtrl *robotCtrl;
    RobotState *robotState;
    Joys joys;
};
