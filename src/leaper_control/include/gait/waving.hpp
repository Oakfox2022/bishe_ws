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
 * @file waving.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief 机器人腿部摆线生成器
 * @version 0.1
 * @date 2025-03-06
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "utils/mathTypes.hpp"
#include "utils/mybot.hpp"
#include <unistd.h>

/*generate linear wave, [0, 1]*/
class Waving
{
public:
    Waving(double period, double ratio, Vec4 bias);
    ~Waving();
    void calcContactPhase(Vec4 &phaseResult, VecInt4 &contactResult, WaveStatus status);
    float getTstance();
    float getTswing();
    float getT();

private:
    void calcWave(Vec4 &phase, VecInt4 &contact, WaveStatus status);

    double tPeriod;
    double stRatio;
    Vec4 biasPhase;

    Vec4 normalTime; // [0, 1]
    Vec4 phases, phasesPast;
    VecInt4 contacts, contactsPast;
    VecInt4 switchStatus; // 1: switching, 0: do not switch
    WaveStatus statusPast;

    double passTime;     // unit: second
    long long startTime; // unit: us
};
