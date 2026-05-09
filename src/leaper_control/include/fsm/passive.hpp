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
 * @file passive.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief 阻尼伏地状态
 * @version 0.1
 * @date 2025-03-06
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "fsm.hpp"

class FsmPassive : public FSMState
{
public:
    FsmPassive(Motions *mot);
    void enter();
    void run();
    void exit();
    FsmMode checkChange();

    float kp[3] = {0.0, 0.0, 0.0}; // PD参数（Hip/Thigh/Calf）
    float kd[3] = {8.0, 8.0, 8.0}; // PD参数（Hip/Thigh/Calf）
};
