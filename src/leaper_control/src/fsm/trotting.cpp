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
 * @file trotting.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief 自由行走状态
 * @version 0.1
 * @date 2025-03-06
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "fsm/trotting.hpp"
#include <iomanip>

FsmTrotting::FsmTrotting(Motions *mot)
    : FSMState(mot, FsmMode::TROTTING),
      estimator(mot->estimator),
      phaseLegs(mot->phase),
      contacts(mot->contact),
      robotModel(mot->robotModel),
      balancing(mot->balance)
{
    gaiting = new Gaiting(mot);
    gaitHeight = 0.05; // 步态高度: 0.08

    kpp = Vec3(70, 70, 70).asDiagonal();        // 位置比例增益: 70, 70, 70
    kdp = Vec3(10, 10, 10).asDiagonal();        // 速度比例增益: 10, 10, 10
    kpw = 780;                                  // 偏航角比例增益: 780
    kdw = Vec3(150, 150, 150).asDiagonal();     // 偏航角速度比例增益: 70, 70, 70
    kpSwing = Vec3(400, 400, 400).asDiagonal(); // 摆动阶段位置比例增益: 400, 400, 400
    kdSwing = Vec3(10, 10, 10).asDiagonal();    // 摆动阶段速度比例增益: 10, 10, 10

    velLimitX << -0.5, 0.5;    // X轴速度限制：m/s
    velLimitY << -0.3, 0.3;    // Y轴速度限制：m/s
    angularLimit << -1.0, 1.0; // 角速度限制：rad/s
}

FsmTrotting::~FsmTrotting()
{
    delete gaiting;
}

void FsmTrotting::enter()
{
    velLimitX << -0.5, 0.5;                   // X轴速度限制：m/s
    robotState->joys.mode = FsmMode::NOTHING; // 重置遥控指令
    pcd = estimator->getPosition();
    pcd(2) = -robotModel->getFeetPosIdeal()(2, 0);
    velCmdBody.setZero();
    yawCmd = robotState->getYaw();
    rdYaw = rotz(yawCmd);
    angSetting.setZero();
    gaiting->restart();
    dYawCmdPast = 0;
    velCmdPast.setZero();
}

void FsmTrotting::exit()
{
    motions->setAllSwing();
    motions->automove = false; // 遥控模式（退出自动模式）
}

FsmMode FsmTrotting::checkChange()
{
    if (robotState->joys.mode == FsmMode::PASSIVE)
        return FsmMode::PASSIVE;
    else if (robotState->joys.mode == FsmMode::DOWNFIXED)
        return FsmMode::STANDFIXED;
    else
        return FsmMode::TROTTING;
}

void FsmTrotting::run()
{
    // [01]状态感知
    posBody = estimator->getPosition();
    velBody = estimator->getVelocity();
    posFeet2BGlobal = estimator->getPosFeet2BGlobal();
    posFeetGlobal = estimator->getFeetPos();
    velFeetGlobal = estimator->getFeetVel();
    rotMatB2G = robotState->getRotMat();
    rotMatG2B = rotMatB2G.transpose();
    joys = robotState->joys;

    // [02]遥控指令解析
    velCmdBody(0) = 0.99 * velCmdPast(0) + 0.01 * limitations(joys.ly, velLimitX(0), velLimitX(1)); // 移动
    velCmdPast(0) = velCmdBody(0);
    velCmdBody(1) = 0.99 * velCmdPast(1) - 0.01 * limitations(joys.lx, velLimitY(0), velLimitY(1));
    velCmdPast(1) = velCmdBody(1);
    velCmdBody(2) = 0;
    dYawCmd = -limitations(joys.rx, angularLimit(0), angularLimit(1)); // 转向
    dYawCmd = 0.9 * dYawCmdPast + 0.1 * dYawCmd;
    dYawCmdPast = dYawCmd;

    // [03]姿态解析
    velSetting = rotMatB2G * velCmdBody; // 移动
    velSetting(0) = saturation(velSetting(0), Vec2(velBody(0) - 0.2, velBody(0) + 0.2));
    velSetting(1) = saturation(velSetting(1), Vec2(velBody(1) - 0.2, velBody(1) + 0.2));
    pcd(0) = saturation(pcd(0) + velSetting(0) * motions->dt, Vec2(posBody(0) - 0.05, posBody(0) + 0.05));
    pcd(1) = saturation(pcd(1) + velSetting(1) * motions->dt, Vec2(posBody(1) - 0.05, posBody(1) + 0.05));
    velSetting(2) = 0;
    yawCmd = yawCmd + dYawCmd * motions->dt; // 转向
    rdYaw = rotz(yawCmd);
    angSetting(2) = dYawCmd;

    //[04] 步态生成
    gaiting->setGait(velSetting.segment(0, 2), angSetting(2), gaitHeight);
    gaiting->run(posFeetGoal, velFeetGoal);

    getTorques(); // 计算关节力矩
    getPosVel();  //  计算关节位置和速度

    if (checkStepOrNot()) // 踏步检测
        motions->setStartWave();
    else
        motions->setAllStance();

    robotCtrl->setTorques(torques);                     // 关节力矩控制
    robotCtrl->setPositions(vec34ToVec12(positions));   // 关节位置控制
    robotCtrl->setVelocities(vec34ToVec12(velocities)); // 关节速度控制

    for (int i(0); i < 4; ++i)
    {
        if ((*contacts)(i) == 0) // 设置摆动阶段的PD增益
        {
            for (int j = 0; j < 3; j++)
            {
                robotCtrl->joints[i * 3 + j].kp = kp_swing[j]; // kp
                robotCtrl->joints[i * 3 + j].kd = kd_swing[j]; // kd
            }
        }
        else // 设置稳定阶段的PD增益
        {
            for (int j = 0; j < 3; j++)
            {
                robotCtrl->joints[i * 3 + j].kp = kp_stable[j]; // kp
                robotCtrl->joints[i * 3 + j].kd = kd_stable[j]; // kd
            }
        }
    }
}

bool FsmTrotting::checkStepOrNot()
{
    if ((fabs(velCmdBody(0)) > 0.03) ||
        (fabs(velCmdBody(1)) > 0.03) ||
        (fabs(errorPos(0)) > 0.08) ||
        (fabs(errorPos(1)) > 0.08) ||
        (fabs(errorVel(0)) > 0.05) ||
        (fabs(errorVel(1)) > 0.05) ||
        (fabs(dYawCmd) > 0.20))
    {
        return true;
    }
    else
    {
        return false;
    }
}

/**
 * @brief 计算关节力矩
 *
 */
void FsmTrotting::getTorques()
{
    if ((fabs(velCmdBody(0)) > 0.1) || (fabs(velCmdBody(1)) > 0.1) || (fabs(dYawCmd) > 0.15))
        kdw = Vec3(250, 250, 250).asDiagonal(); // 偏航角速度比例增益
    else
        kdw = Vec3(150, 150, 150).asDiagonal(); // 偏航角速度比例增益

    errorPos = pcd - posBody;        // 位置误差
    errorVel = velSetting - velBody; // 速度误差

    ddPcd = kpp * errorPos + kdp * errorVel;
    dWbd = kpw * rotMatToExp(rdYaw * rotMatG2B) + kdw * (angSetting - robotState->getGyroGlobal());

    // 对期望加速度在X/Y/Z轴方向进行饱和处理, 限制范围在[-3, 3]
    ddPcd(0) = saturation(ddPcd(0), Vec2(-3, 3));
    ddPcd(1) = saturation(ddPcd(1), Vec2(-3, 3));
    ddPcd(2) = saturation(ddPcd(2), Vec2(-5, 5));

    // 对期望偏航角速度变化在X/Y/Z轴方向进行饱和处理, 限制范围在[-40, 40]
    dWbd(0) = saturation(dWbd(0), Vec2(-40, 40));
    dWbd(1) = saturation(dWbd(1), Vec2(-40, 40));
    dWbd(2) = saturation(dWbd(2), Vec2(-15, 15));

    // 通过平衡算法计算脚部的全局受力
    forceFeetGlobal = -balancing->calF(ddPcd, dWbd, rotMatB2G, posFeet2BGlobal, *contacts);

    for (int i(0); i < 4; ++i)
    {
        if ((*contacts)(i) == 0) // 未触地
        {
            // 若处于摆动状态，根据摆动阶段的位置和速度误差重新计算该脚的受力
            forceFeetGlobal.col(i) =
                kpSwing * (posFeetGoal.col(i) - posFeetGlobal.col(i)) +
                kdSwing * (velFeetGoal.col(i) - velFeetGlobal.col(i));
        }
    }

    forceFeetBody = rotMatG2B * forceFeetGlobal;
    Vec12 poss = vec34ToVec12(robotState->getPositions());
    torques = robotModel->getTau(poss, forceFeetBody); // 关节力矩
}

/**
 * @brief 计算关节位置和速度
 *
 */
void FsmTrotting::getPosVel()
{
    Vec34 posFeet2Body = robotModel->getFeet2BPositions(*robotState, FrameType::BODY);
    for (int i(0); i < 4; ++i)
    {
        posFeet2BGoal.col(i) = rotMatG2B * (posFeetGoal.col(i) - posBody);
        velFeet2BGoal.col(i) = rotMatG2B * (velFeetGoal.col(i) - velBody);
        // posFeet2BGoal(2, i) = posFeetGoal(2, i) + robotModel->getFeetPosIdeal()(2, 0);
        // velFeet2BGoal.col(i) = rotMatG2B * (velFeetGoal.col(i) - velBody - rotMatB2G * (skew(robotState->getGyro()) * _posFeet2B.col(i)) );  //  c.f formula (6.12)
    }

    positions = vec12ToVec34(robotModel->getPositions(posFeet2BGoal, FrameType::BODY));
    velocities = vec12ToVec34(robotModel->getVelocities(posFeet2Body, velFeet2BGoal, FrameType::BODY));
}
