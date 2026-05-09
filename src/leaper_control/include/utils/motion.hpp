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
 * @file motion.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief 运动控制参数
 * @version 0.1
 * @date 2025-04-08
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "utils/state.hpp"
#include "robot/quadrobot.hpp"
#include "gait/waving.hpp"
#include "ctrl/estimator.hpp"
#include "ctrl/balance.hpp"
#include <string>
#include <iostream>

struct Motions
{
public:
    Motions()
    {
        ctrls = new RobotCtrl();
        states = new RobotState();
        contact = new VecInt4;
        phase = new Vec4;
        *contact = VecInt4(0, 0, 0, 0);
        *phase = Vec4(0.5, 0.5, 0.5, 0.5);

        automove = false;
        slamEnable = false;
    }
    ~Motions()
    {
        delete ctrls;
        delete states;
        delete robotModel;
        delete waving;
        delete estimator;
        delete balance;
    }
    RobotCtrl *ctrls;
    RobotState *states;
    QuadRobot *robotModel;
    Waving *waving;
    Estimator *estimator;
    Balancing *balance;
    VecInt4 *contact;
    Vec4 *phase;
    double dt;        // 控制周期：s
    bool simulation;  // 是否启动仿真（否则控制实机）
    bool odomEnable;  // 是否启动里程计
    bool twistEnable; // 是否接收速控指令
    bool automove;    // 自动控制运动（导航、跟随）
    bool slamEnable;
    bool keyBoard;     //是否启动键盘控制
    bool tfEnable;     //是否发布tf

    void upWaving()
    {
        waving->calcContactPhase(*phase, *contact, waveStatus);
    }

    void setAllStance()
    {
        waveStatus = WaveStatus::STANCE_ALL;
    }

    void setAllSwing()
    {
        waveStatus = WaveStatus::SWING_ALL;
    }

    void setStartWave()
    {
        waveStatus = WaveStatus::WAVE_ALL;
    }

    void geneObj()
    {
        estimator = new Estimator(robotModel, states, contact, phase, dt);
        balance = new Balancing(robotModel);
    }

private:
    WaveStatus waveStatus = WaveStatus::SWING_ALL;
};
