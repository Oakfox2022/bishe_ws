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
 * @file trotMpc.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief MPC对角行走状态
 * @version 0.1
 * @date 2025-03-06
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "fsm/fsm.hpp"
#include "gait/gaiting.hpp"
#include "ctrl/balance.hpp"
#include "ctrl/mpc.hpp"
#include <thread>
#include <mutex>
#include <semaphore.h>

class FsmTrotMpc : public FSMState
{
public:
  FsmTrotMpc(Motions *mot);
  ~FsmTrotMpc();
  void enter();
  void run();
  void exit();
  virtual FsmMode checkChange();
  Eigen::Matrix<double, 3, MPC_NUM_LEG> handleMPC(MpcStates &state, double dt);

  MpcStates mpcStates;                  // MPC控制器状态参数
  float kp_swing[3] = {3.0, 3.0, 3.0};  // 摆动项PD参数（Hip/Thigh/Calf）
  float kd_swing[3] = {2.0, 2.0, 2.0};  // 摆动项PD参数（Hip/Thigh/Calf）
  float kp_stable[3] = {0.8, 0.8, 0.8}; // 稳态PD参数（Hip/Thigh/Calf）
  float kd_stable[3] = {0.8, 0.8, 0.8}; // 稳态PD参数（Hip/Thigh/Calf）
  Vec2 velLimitX;

private:
  void getTorques();
  void getPosVel();
  void calcBalanceKp();
  bool checkStepOrNot();

  Estimator *estimator;
  Vec4 *phaseLegs;
  VecInt4 *contacts;
  QuadRobot *robotModel;
  Gaiting *gaiting;

  int counterMpc = 0; // MPC控制周期计数器

  // 机器人状态参数
  Vec3 posBody, velBody;
  Vec34 posFeetGlobal, velFeetGlobal;
  Vec34 posFeet2BGlobal;
  RotMat rotMatB2G, rotMatG2B;

  // 机器人控制参数
  Vec3 pcd;
  Vec3 velSetting, velCmdBody, velCmdPast;
  double yawCmd, dYawCmd;
  double dYawCmdPast;
  Vec3 angSetting;
  Vec34 posFeetGoal, velFeetGoal;
  Vec34 posFeet2BGoal, velFeet2BGoal;
  Vec34 forceFeetGlobal, forceFeetBody;
  Vec34 positions, velocities;
  Vec12 torques;
  double gaitHeight;
  Mat3 kpSwing, kdSwing;
  Vec2 velLimitY, angularLimit;

  // 基于QP的MPC控制器
  OsqpEigen::Solver solver;
};
