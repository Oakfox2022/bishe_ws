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
 * @file filter.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief 低通滤波器
 * @version 0.1
 * @date 2025-04-08
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "ctrl/filter.hpp"
#include <math.h>

/**
 * Low Pass Filter to prevent high frequency signal
 * @param period sample period
 * @param fre cut frequency
 */
LowPassing::LowPassing(const double period, const double fre)
{
    weight_ = 1.0 / (1.0 + 1.0 / (2.0 * M_PI * period * fre));
    start_ = false;
}

void LowPassing::addValue(const double newValue)
{
    if (!start_)
    {
        start_ = true;
        pass_value_ = newValue;
    }
    pass_value_ = weight_ * newValue + (1 - weight_) * pass_value_;
}

double LowPassing::getValue() const
{
    return pass_value_;
}

void LowPassing::clear()
{
    start_ = false;
}