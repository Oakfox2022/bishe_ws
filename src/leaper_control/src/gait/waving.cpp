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

#include "gait/waving.hpp"
#include <iostream>
#include <sys/time.h>
#include <math.h>

Waving::Waving(double period, double ratio, Vec4 bias)
    : tPeriod(period), // 步长周期
      stRatio(ratio),  // 触地项周期占比
      biasPhase(bias)  // 初始相位偏移
{
    if ((stRatio >= 1) || (stRatio <= 0))
    {
        std::cout << "[ERROR] Waving: The ratio must between [0, 1]" << std::endl;
        exit(-1);
    }

    for (int i(0); i < bias.rows(); ++i)
    {
        if ((bias(i) > 1) || (bias(i) < 0))
        {
            std::cout << "[ERROR] Waving: The bias must between [0, 1]" << std::endl;
            exit(-1);
        }
    }

    startTime = getSystemTime();
    contactsPast.setZero();
    phasesPast << 0.5, 0.5, 0.5, 0.5;
    statusPast = WaveStatus::SWING_ALL;
}

Waving::~Waving() {}

void Waving::calcContactPhase(Vec4 &phaseResult, VecInt4 &contactResult, WaveStatus status)
{
    calcWave(phases, contacts, status);
    if (status != statusPast)
    {
        if (switchStatus.sum() == 0)
            switchStatus.setOnes();
        calcWave(phasesPast, contactsPast, statusPast);
        if ((status == WaveStatus::STANCE_ALL) && (statusPast == WaveStatus::SWING_ALL))
            contactsPast.setOnes();
        else if ((status == WaveStatus::SWING_ALL) && (statusPast == WaveStatus::STANCE_ALL))
            contactsPast.setZero();
    }

    if (switchStatus.sum() != 0)
    {
        for (int i(0); i < 4; ++i)
        {
            if (contacts(i) == contactsPast(i))
                switchStatus(i) = 0;
            else
            {
                contacts(i) = contactsPast(i);
                phases(i) = phasesPast(i);
            }
        }
        if (switchStatus.sum() == 0)
            statusPast = status;
    }

    phaseResult = phases;
    contactResult = contacts;
}

float Waving::getTstance()
{
    return tPeriod * stRatio;
}

float Waving::getTswing()
{
    return tPeriod * (1 - stRatio);
}

float Waving::getT()
{
    return tPeriod;
}

void Waving::calcWave(Vec4 &phase, VecInt4 &contact, WaveStatus status)
{
    if (status == WaveStatus::WAVE_ALL)
    {
        passTime = (double)(getSystemTime() - startTime) * 1e-6;
        for (int i(0); i < 4; ++i)
        {
            normalTime(i) = fmod(passTime + tPeriod - tPeriod * biasPhase(i), tPeriod) / tPeriod;
            if (normalTime(i) < stRatio)
            {
                contact(i) = 1;
                phase(i) = normalTime(i) / stRatio;
            }
            else
            {
                contact(i) = 0;
                phase(i) = (normalTime(i) - stRatio) / (1 - stRatio);
            }
        }
    }
    else if (status == WaveStatus::SWING_ALL)
    {
        contact.setZero();
        phase << 0.5, 0.5, 0.5, 0.5;
    }
    else if (status == WaveStatus::STANCE_ALL)
    {
        contact.setOnes();
        phase << 0.5, 0.5, 0.5, 0.5;
    }
}
