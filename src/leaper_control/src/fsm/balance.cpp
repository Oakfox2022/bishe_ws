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
 * @file balance.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief 机器人平衡（测试）状态
 * @version 0.1
 * @date 2025-03-06
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "fsm/balance.hpp"

FsmBalance::FsmBalance(Motions *mot)
    : FSMState(mot, FsmMode::BALANCE),
      estimator(mot->estimator), robotModel(mot->robotModel),
      balancing(mot->balance), contacts(mot->contact)
{
    kpw = 200;
    kpp = Vec3(150, 150, 150).asDiagonal();
    kpd = Vec3(25, 25, 25).asDiagonal();
    kdw = Vec3(30, 30, 30).asDiagonal();

    velLimitX << -0.05, 0.05;    // X轴速度限制：m/s
    velLimitY << -0.05, 0.05;    // Y轴速度限制：m/s
    velLimitZ << -0.04, 0.04;    // Z轴速度限制：m/s
    angularLimit << -0.35, 0.35; // 角速度限制：rad/s
}

void FsmBalance::enter()
{
    robotState->joys.mode = FsmMode::NOTHING; // 重置遥控指令
    pcdInit = estimator->getPosition();
    pcd = pcdInit;
    rdInit = robotState->getRotMat();
    motions->setAllStance();
}

void FsmBalance::run()
{
    // 遥控指令解析
    joys = robotState->joys;
    pcd(0) = pcdInit(0) + limitations(joys.ly, velLimitX(0), velLimitX(1));
    pcd(1) = pcdInit(1) - limitations(joys.lx, velLimitY(0), velLimitY(1));
    pcd(2) = pcdInit(2) + limitations(joys.ry, velLimitZ(0), velLimitZ(1));

    float yaw = limitations(joys.rx, angularLimit(0), angularLimit(1));
    rd = rpyToRotMat(0, 0, yaw) * rdInit;

    posBody = estimator->getPosition();  // 位置
    velBody = estimator->getVelocity();  // 速度
    rotMatB2G = robotState->getRotMat(); // 获取机体从机体坐标系到全局坐标系的旋转矩阵
    rotMatG2B = rotMatB2G.transpose();   // 计算全局坐标系到机体坐标系的旋转矩阵

    calcTau();

    // 设置PD参数
    for (int i = 0; i < 4; i++)
    {
        for (int j = 0; j < 3; j++)
        {
            robotCtrl->joints[i * 3 + j].kp = kp[j]; // kp
            robotCtrl->joints[i * 3 + j].kd = kd[j]; // kd
        }
    }
    robotCtrl->setTorques(torques);
    robotCtrl->setPositions(positions);
}

void FsmBalance::exit()
{
    motions->setAllSwing();
}

FsmMode FsmBalance::checkChange()
{
    if (robotState->joys.mode == FsmMode::PASSIVE)
        return FsmMode::PASSIVE;
    else if (robotState->joys.mode == FsmMode::DOWNFIXED)
        return FsmMode::STANDFIXED;
    else
        return FsmMode::BALANCE;
}

void FsmBalance::calcTau()
{

    ddPcd = kpp * (pcd - posBody) + kpd * (Vec3(0, 0, 0) - velBody);
    dWbd = kpw * rotMatToExp(rd * rotMatG2B) + kdw * (Vec3(0, 0, 0) - robotState->getGyroGlobal());
    posFeet2BGlobal = estimator->getPosFeet2BGlobal();

    forceFeetGlobal = -balancing->calF(ddPcd, dWbd, rotMatB2G, posFeet2BGlobal, *contacts);
    forceFeetBody = rotMatG2B * forceFeetGlobal;

    positions = vec34ToVec12(robotState->getPositions());
    torques = robotModel->getTau(positions, forceFeetBody);
}