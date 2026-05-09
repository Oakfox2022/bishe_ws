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
 * @file swing.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief 单腿摆腿测试状态
 * @version 0.1
 * @date 2025-03-06
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "fsm/swing.hpp"

FsmSwing::FsmSwing(Motions *mot)
    : FSMState(mot, FsmMode::SWING)
{
    velLimitX << -0.15, 0.15; // X轴速度限制：m/s
    velLimitY << -0.15, 0.15; // Y轴速度限制：m/s
    velLimitZ << -0.05, 0.20; // Z轴速度限制：m/s

    kpp = Vec3(20, 20, 50).asDiagonal(); // 位置比例增益: 70, 70, 70
    kdp = Vec3(5, 5, 20).asDiagonal();   // 速度比例增益: 10, 10, 10
}

void FsmSwing::enter()
{
    robotState->joys.mode = FsmMode::NOTHING; // 重置遥控指令
    for (int i = 0; i < 4; i++)
    {
        robotCtrl->setVelocityZero(i);
        robotCtrl->setTorqueZero(i);
    }

    // 设置PD参数
    for (int i = 0; i < 3; i++)
    {
        robotCtrl->joints[i].kp = kp[i]; // kp
        robotCtrl->joints[i].kd = kd[i]; // kd
    }
    for (int i = 3; i < 12; i++) // 其它三只腿锁定站立
    {
        robotCtrl->joints[i].kp = 180.0; // kp
        robotCtrl->joints[i].kd = 8.0;   // kd
    }

    for (int i = 0; i < 12; i++)
        robotCtrl->joints[i].position = robotState->joints[i].position;

    initFeetPos = motions->robotModel->getFeet2BPositions(*robotState, FrameType::HIP);
    feetPos = initFeetPos;
    initPos = initFeetPos.col(0);
    motions->setAllSwing();
}

void FsmSwing::run()
{
    joys = robotState->joys;

    if (joys.ly > 0)
        posGoal(0) = invNormalize(joys.ly, initPos(0), initPos(0) + velLimitX(1), 0, 1);
    else
        posGoal(0) = invNormalize(joys.ly, initPos(0) + velLimitX(0), initPos(0), -1, 0);
    if (joys.lx > 0)
        posGoal(1) = invNormalize(joys.lx, initPos(1, 0), initPos(1) + velLimitY(1), 0, 1);
    else
        posGoal(1) = invNormalize(joys.lx, initPos(1) + velLimitY(0), initPos(1), -1, 0);
    if (joys.ry > 0)
        posGoal(2) = invNormalize(joys.ry, initPos(2), initPos(2) + velLimitZ(1), 0, 1);
    else
        posGoal(2) = invNormalize(joys.ry, initPos(2) + velLimitZ(0), initPos(2), -1, 0);

    getPositions(); // 计算关节位置
    getTorques();   // 计算关节力矩
}

void FsmSwing::exit() {}

FsmMode FsmSwing::checkChange()
{
    if (robotState->joys.mode == FsmMode::PASSIVE)
        return FsmMode::PASSIVE;
    else if (robotState->joys.mode == FsmMode::DOWNFIXED)
        return FsmMode::STANDFIXED;
    else
        return FsmMode::SWING;
}

void FsmSwing::getPositions()
{
    feetPos.col(0) = posGoal;
    targetPos = motions->robotModel->getPositions(feetPos, FrameType::HIP);
    robotCtrl->setPositions(targetPos);
}

void FsmSwing::getTorques()
{
    Vec3 pos0 = motions->robotModel->getFootPosition(*robotState, 0, FrameType::HIP);
    Vec3 vel0 = motions->robotModel->getFootVelocity(*robotState, 0);
    Vec3 force0 = kpp * (posGoal - pos0) + kdp * (-vel0);

    Vec12 torque;
    torque.setZero();
    Mat3 jaco0 = motions->robotModel->getJaco(*robotState, 0);

    torque.segment(0, 3) = jaco0.transpose() * force0;
    robotCtrl->setTorques(torque);
}