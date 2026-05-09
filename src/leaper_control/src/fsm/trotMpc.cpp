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
 * @file trotMpc.cpp
 * @author Leo (liaotengjun@saishukeji.com)
 * @brief 基于MPC的对角行走步态控制
 * @version 0.1
 * @date 2025-05-12
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "fsm/trotMpc.hpp"
#include <iomanip>

FsmTrotMpc::FsmTrotMpc(Motions *mot)
    : FSMState(mot, FsmMode::TROTMPC),
      estimator(mot->estimator),
      phaseLegs(mot->phase),
      contacts(mot->contact),
      robotModel(mot->robotModel)
{
    gaiting = new Gaiting(mot);
    gaitHeight = 0.05;                          // 步态高度: 0.08
    kpSwing = Vec3(400, 400, 400).asDiagonal(); // 摆动阶段位置比例增益: 400, 400, 400
    kdSwing = Vec3(10, 10, 10).asDiagonal();    // 摆动阶段速度比例增益: 10, 10, 10
    velLimitX << -0.5, 0.5;                     // X轴速度限制：m/s
    velLimitY << -0.3, 0.3;                     // Y轴速度限制：m/s
    angularLimit << -0.8, 0.8;                  // 角速度限制：rad/s
}

FsmTrotMpc::~FsmTrotMpc()
{
    delete gaiting;
}

void FsmTrotMpc::enter()
{
	velLimitX << -0.5, 0.5; // X轴速度限制：m/s
    counterMpc = 0;
    mpcStates.reset();                        // MPC控制器状态初始化
    robotState->joys.mode = FsmMode::NOTHING; // 重置遥控指令
    pcd = estimator->getPosition();
    pcd(2) = -robotModel->getFeetPosIdeal()(2, 0);
    velCmdBody.setZero();
    yawCmd = robotState->getYaw();
    angSetting.setZero();
    gaiting->restart();
    dYawCmdPast = 0;
    velCmdPast.setZero();
}

void FsmTrotMpc::exit()
{
    motions->automove = false; // 遥控模式（退出自动模式）
    motions->setAllSwing();
}

FsmMode FsmTrotMpc::checkChange()
{
    if (robotState->joys.mode == FsmMode::PASSIVE)
        return FsmMode::PASSIVE;
    else if (robotState->joys.mode == FsmMode::DOWNFIXED)
        return FsmMode::STANDFIXED;
    else
        return FsmMode::TROTMPC;
}

void FsmTrotMpc::run()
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
    dYawCmd = -limitations(joys.rx, angularLimit(0), angularLimit(1));
    dYawCmd = 0.99 * dYawCmdPast + 0.01 * dYawCmd;
    dYawCmdPast = dYawCmd;

    // [03]姿态解析
    velSetting = rotMatB2G * velCmdBody; // 移动
    velSetting(0) = saturation(velSetting(0), Vec2(velBody(0) - 0.2, velBody(0) + 0.2));
    velSetting(1) = saturation(velSetting(1), Vec2(velBody(1) - 0.2, velBody(1) + 0.2));
    pcd(0) = saturation(pcd(0) + velSetting(0) * motions->dt, Vec2(posBody(0) - 0.05, posBody(0) + 0.05));
    pcd(1) = saturation(pcd(1) + velSetting(1) * motions->dt, Vec2(posBody(1) - 0.05, posBody(1) + 0.05));
    velSetting(2) = 0;
    yawCmd = yawCmd + dYawCmd * motions->dt; // Turning
    angSetting(2) = dYawCmd;
    mpcStates.robotEuler = robotState->quatToRPY(); // MPC控制状态更新
    mpcStates.robotPos = posBody;
    mpcStates.robotAngluar = robotState->getRPYD();
    mpcStates.robotVelocity = velBody; //
    mpcStates.robotMatB2G = rotMatB2G;
    mpcStates.robotCmdVel = velCmdBody;
    mpcStates.robotCmdYaw[2] = dYawCmd;
    mpcStates.footPos2Bady = posFeet2BGlobal;
    mpcStates.contacts = *contacts;
    mpcStates.robotPosGoal[2] = pcd(2);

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

bool FsmTrotMpc::checkStepOrNot()
{
    if ((fabs(velCmdBody(0)) > 0.03) ||
        (fabs(velCmdBody(1)) > 0.03) ||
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
void FsmTrotMpc::getTorques()
{
    counterMpc++;
    if (counterMpc >= 10) // 500Hz / 10 = 50Hz
    {
        forceFeetGlobal = -handleMPC(mpcStates, 0.02); // MPC 控制周期
        counterMpc = 0;
    }

    for (int i(0); i < 4; ++i)
    {
        if ((*contacts)(i) == 0)
        {
            forceFeetGlobal.col(i) = kpSwing * (posFeetGoal.col(i) - posFeetGlobal.col(i)) +
                                     kdSwing * (velFeetGoal.col(i) - velFeetGlobal.col(i));
        }
    }

    forceFeetBody = rotMatG2B * forceFeetGlobal;
    Vec12 poss = vec34ToVec12(robotState->getPositions());
    torques = robotModel->getTau(poss, forceFeetBody);
}

/**
 * @brief 计算关节位置和速度
 *
 */
void FsmTrotMpc::getPosVel()
{
    Vec34 posFeet2Body = robotModel->getFeet2BPositions(*robotState, FrameType::BODY);

    for (int i(0); i < 4; ++i)
    {
        posFeet2BGoal.col(i) = rotMatG2B * (posFeetGoal.col(i) - posBody);
        velFeet2BGoal.col(i) = rotMatG2B * (velFeetGoal.col(i) - velBody);
        // velFeet2BGoal.col(i) = rotMatG2B * (velFeetGoal.col(i) - velBody - rotMatB2G * (skew(robotState->getGyro()) * posFeet2Body.col(i)) );  //  c.f formula (6.12)
    }

    positions = vec12ToVec34(robotModel->getPositions(posFeet2BGoal, FrameType::BODY));
    velocities = vec12ToVec34(robotModel->getVelocities(posFeet2Body, velFeet2BGoal, FrameType::BODY));
}

/**
 * @brief 基于MPC计算腿部力矩
 *
 * @param state
 * @param dt
 * @return Eigen::Matrix<double, 3, MPC_NUM_LEG>
 */
Eigen::Matrix<double, 3, MPC_NUM_LEG> FsmTrotMpc::handleMPC(MpcStates &state, double dt)
{
    Eigen::Matrix<double, 3, MPC_NUM_LEG> foot_forces_grf;

    ConvexMpc mpc_solver = ConvexMpc(state.qWeights, state.rWeights);
    mpc_solver.reset();

    state.robotStates << state.robotEuler[0], state.robotEuler[1], state.robotEuler[2],
        state.robotPos[0], state.robotPos[1], state.robotPos[2],
        state.robotAngluar[0], state.robotAngluar[1], state.robotAngluar[2],
        state.robotVelocity[0], state.robotVelocity[1], state.robotVelocity[2],
        -9.8;

    // initialize the desired mpc states trajectory
    state.robotCmdVelWorld = state.robotMatB2G * state.robotCmdVel;
    state.robotCmdYawWorld = state.robotMatB2G * state.robotCmdYaw;
    // state.robotCmdYaw = state.robotMatB2G * state.robotCmdYaw;

    // state.robotStatesGoal.resize(13 * MPC_PLAN_HORIZON);
    for (int i = 0; i < MPC_PLAN_HORIZON; ++i)
    {
        state.robotStatesGoal.segment(i * 13, 13)
            << state.robotEulerGoal[0],
            state.robotEulerGoal[1],
            // 0,
            // 0,
            // state.robotEuler[2] + state.robotCmdYawWorld[2] * dt * (i + 1),
            state.robotEuler[2] + state.robotCmdYawWorld[2] * dt * (i + 1),
            state.robotPos[0] + state.robotCmdVelWorld[0] * dt * (i + 1),
            state.robotPos[1] + state.robotCmdVelWorld[1] * dt * (i + 1),
            state.robotPosGoal[2],
            state.robotCmdYawWorld[0],
            state.robotCmdYawWorld[1],
            state.robotCmdYawWorld[2],
            state.robotCmdVelWorld[0],
            state.robotCmdVelWorld[1],
            0,
            -9.8;
    }

    // a single A_c is computed for the entire reference trajectory
    mpc_solver.calculate_A_mat_c(state.robotEuler); // 计算单刚体动力学模型中连续矩阵A

    // for each point in the reference trajectory, an approximate B_c matrix is computed using desired values of euler angles and feet positions
    // from the reference trajectory and foot placement controller
    for (int i = 0; i < MPC_PLAN_HORIZON; i++)
    {
        // calculate current B_c matrix
        mpc_solver.calculate_B_mat_c(robotModel->getRobMass(),
                                     Vec3(0.0786, 0.24575, 0.2717).asDiagonal(), // robotModel->getRobInertial(),
                                     state.robotMatB2G,
                                     state.footPos2Bady);
        // state space discretization, calculate A_d and current B_d
        mpc_solver.state_space_discretization(dt);

        // store current B_d matrix
        mpc_solver.B_mat_d_list.block<13, 12>(i * 13, 0) = mpc_solver.B_mat_d;
    }

    // calculate QP matrices
    mpc_solver.calculate_qp_mats(state);

    // solve
    if (!solver.isInitialized())
    {
        solver.settings()->setVerbosity(false);
        solver.settings()->setWarmStart(true);
        solver.data()->setNumberOfVariables(MPC_NUM_DOF * MPC_PLAN_HORIZON);
        solver.data()->setNumberOfConstraints(MPC_CONSTRAINT_DIM * MPC_PLAN_HORIZON);
        solver.data()->setLinearConstraintsMatrix(mpc_solver.linear_constraints);
        solver.data()->setHessianMatrix(mpc_solver.hessian);
        solver.data()->setGradient(mpc_solver.gradient);
        solver.data()->setLowerBound(mpc_solver.lb);
        solver.data()->setUpperBound(mpc_solver.ub);
        solver.initSolver();
    }
    else
    {
        solver.updateHessianMatrix(mpc_solver.hessian);
        solver.updateGradient(mpc_solver.gradient);
        solver.updateLowerBound(mpc_solver.lb);
        solver.updateUpperBound(mpc_solver.ub);
    }
    solver.solveProblem(); // solver.solve();
    Eigen::VectorXd solution = solver.getSolution();
    for (int i = 0; i < MPC_NUM_LEG; ++i)
    {
        if (!isnan(solution.segment<3>(i * 3).norm()))
            foot_forces_grf.block<3, 1>(0, i) = solution.segment<3>(i * 3);
    }

    return foot_forces_grf;
}
