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
 * @file running.hpp
 * @author Leo (liaotengjun@saishukeji.com)
 * @brief 基于强化学习（RL）的智能体运动控制
 * @version 0.1
 * @date 2025-05-23
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "rl/rl.hpp"
#include "rl/obser.hpp"
#include <csignal>
#include "fsm/fsm.hpp"

class FsmRunning : public RL, public FSMState
{
public:
    FsmRunning(Motions *mot);
    ~FsmRunning();
    void enter();
    void run();
    void exit();
    virtual FsmMode checkChange();

private:
    int frequency = 0; // RL控制周期计数器
    RobotStates<double> robot_state;
    RobotCommand<double> robot_command;

    // rl functions
    torch::Tensor Forward() override;
    void RunModel();
    void GetState(RobotStates<double> *state) override;
    void SetCommand(const RobotCommand<double> *command) override;
    void RobotControl();

    // history buffer
    ObserBuff history_obs_buf;
    torch::Tensor history_obs;
};
