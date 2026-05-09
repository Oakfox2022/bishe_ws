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
 * @file mybot.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief
 * @version 0.1
 * @date 2025-04-08
 *
 * @copyright Copyright (c) 2025
 *
 */

#include <iostream>
#include <sstream>

/**
 * @brief 机器人步态模式
 *
 */
enum class FsmMode
{
    NOTHING,    // 无效状态
    PASSIVE,    // 阻尼伏地
    DOWNFIXED,  // 锁定下伏
    STANDFIXED, // 锁定站立
    STANDFREE,  // 自由站立
    SWING,      // 摆腿测试
    BALANCE,    // 平衡测试
    STEPPING,   // 踏步测试
    TROTTING,   // 对角行走
    TROTMPC,    // 基于MPC的对角行走
    RUNNING,    // 基于RL的对角行走
};

/**
 * @brief 姿态类型
 *
 */
enum class FrameType
{
    BODY,
    HIP,
    GLOBAL
};

/**
 * @brief 步态状态
 *
 */
enum class WaveStatus
{
    STANCE_ALL, // 所有脚站立
    SWING_ALL,  // 所有脚摆动
    WAVE_ALL    // 所有脚摆动
};
