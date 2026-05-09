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
 * @file mpc.hpp
 * @author Leo (liaotengjun@saishukeji.com)
 * @brief
 * @version 0.1
 * @date 2025-05-12
 *
 * @copyright Copyright (c) 2025
 *
 */

#include <vector>
#include <chrono>
#include "OsqpEigen/OsqpEigen.h"
#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <unsupported/Eigen/MatrixFunctions>

#define MPC_PLAN_HORIZON 10   // 预测时域长度，即MPC预测未来多少步
#define MPC_STATE_DIM 13      // 机器人状态的维度，描述机器人状态所需的变量数量
#define MPC_CONSTRAINT_DIM 20 // 约束的维度，MPC问题中约束条件的数量
#define MPC_NUM_LEG 4         // 机器人腿的数量
#define MPC_NUM_DOF 12        // 机器人自由度的数量

class MpcStates
{
public:
    MpcStates()
    {
        reset();
    }

    /**
     * @brief 重置MPC状态和参数为默认值
     */
    void reset()
    {
        qWeights.resize(13); // 调整状态权重向量的大小为13
        rWeights.resize(12); // 调整控制输入权重向量的大小为12

        // 设置状态权重：对不同状态变量偏离目标的惩罚强度
        qWeights << 20.0, 10.0, 1.0, // 姿态权重（roll, pitch, yaw）
            30.0, 100.0, 450.0,      // 位置权重（X/Y/Z）
            0.05, 0.05, 0.05,        // 速度权重（X/Y/Z）
            10.0, 10.0, 10.0,        // 角速度权重（X/Y/Z）
            0.0;                     // 重力权重

        // 设置控制输入权重：对不同控制输入变量的惩罚强度
        rWeights << 3e-6, 3e-6, 3e-7, // FR 脚力
            3e-6, 3e-6, 3e-7,         // FL 脚力
            3e-6, 3e-6, 3e-7,         // BR 脚力
            3e-6, 3e-6, 3e-7;         // BL 脚力

        robotPosGoal.setZero();
        robotEulerGoal.setZero();
        robotCmdVel.setZero();
        robotCmdYaw.setZero();
        robotPos.setZero();
        robotEuler.setZero();
        robotMatB2G.setZero();
        robotVelocity.setZero();
        robotAngluar.setZero();
        footPos2Bady.setZero();
        contacts.setZero();
    }
    // MPC权重参数
    Eigen::VectorXd qWeights; // 状态权重向量，用于在MPC优化问题中对不同状态变量的误差进行加权
    Eigen::VectorXd rWeights; // 控制输入权重向量，用于在MPC优化问题中对不同控制输入变量进行加权

    // 机器人控制状态（目标）
    Eigen::Vector3d robotPosGoal;   // 目标位置（x、y、z）
    Eigen::Vector3d robotEulerGoal; // 目标姿态（roll, pitch, yaw）
    Eigen::Vector3d robotCmdVel;    // 机器人的指令速度（x、y、z）
    Eigen::Vector3d robotCmdVelWorld;
    Eigen::Vector3d robotCmdYawWorld;
    Eigen::Vector3d robotCmdYaw;

    Eigen::Matrix<double, MPC_STATE_DIM, 1> robotStates;                        // 机器人当前状态
    Eigen::Matrix<double, MPC_STATE_DIM * MPC_PLAN_HORIZON, 1> robotStatesGoal; // 机器人目标状态

    // 机器人状态参数
    Eigen::Vector3d robotPos;
    Eigen::Vector3d robotEuler;
    Eigen::Matrix3d robotMatB2G;
    Eigen::Vector3d robotVelocity;
    Eigen::Vector3d robotAngluar;
    Eigen::Matrix<double, 3, MPC_NUM_LEG> footPos2Bady;
    Eigen::Matrix<int, 4, 1> contacts;
};

class ConvexMpc
{
public:
    ConvexMpc(Eigen::VectorXd &q_weights_, Eigen::VectorXd &r_weights_);
    void reset();
    void calculate_A_mat_c(Eigen::Vector3d robotEuler);
    void calculate_B_mat_c(double robot_mass, const Eigen::Matrix3d &a1_trunk_inertia, Eigen::Matrix3d robotMatB2G,
                           Eigen::Matrix<double, 3, MPC_NUM_LEG> foot_pos);
    void state_space_discretization(double dt);
    void calculate_qp_mats(MpcStates &state);
    double mu;
    double fz_min;
    double fz_max;

    Eigen::Matrix<double, MPC_STATE_DIM * MPC_PLAN_HORIZON, 1> q_weights_mpc;
    Eigen::Matrix<double, MPC_NUM_DOF * MPC_PLAN_HORIZON, 1> r_weights_mpc;
    Eigen::DiagonalMatrix<double, MPC_STATE_DIM * MPC_PLAN_HORIZON> Q;
    Eigen::DiagonalMatrix<double, MPC_NUM_DOF * MPC_PLAN_HORIZON> R;
    Eigen::SparseMatrix<double> Q_sparse;
    Eigen::SparseMatrix<double> R_sparse;
    Eigen::Matrix<double, MPC_STATE_DIM, MPC_STATE_DIM> A_mat_c;
    Eigen::Matrix<double, MPC_STATE_DIM, MPC_NUM_DOF> B_mat_c;
    Eigen::Matrix<double, MPC_STATE_DIM, MPC_STATE_DIM> A_mat_d;
    Eigen::Matrix<double, MPC_STATE_DIM, MPC_NUM_DOF> B_mat_d;
    Eigen::Matrix<double, MPC_STATE_DIM * MPC_PLAN_HORIZON, MPC_NUM_DOF> B_mat_d_list;
    Eigen::Matrix<double, MPC_STATE_DIM * MPC_PLAN_HORIZON, MPC_STATE_DIM> A_qp;
    Eigen::Matrix<double, MPC_STATE_DIM * MPC_PLAN_HORIZON, MPC_NUM_DOF * MPC_PLAN_HORIZON> B_qp;

    Eigen::SparseMatrix<double> hessian;                               // P
                                                                       //    Eigen::VectorXd gradient; // q
    Eigen::SparseMatrix<double> linear_constraints;                    // Ac
                                                                       //    Eigen::VectorXd lb;
                                                                       //    Eigen::VectorXd ub;
    Eigen::Matrix<double, MPC_NUM_DOF * MPC_PLAN_HORIZON, 1> gradient; // q
    Eigen::Matrix<double, MPC_CONSTRAINT_DIM * MPC_PLAN_HORIZON, 1> lb;
    Eigen::Matrix<double, MPC_CONSTRAINT_DIM * MPC_PLAN_HORIZON, 1> ub;

    static Eigen::Matrix3d skew(Eigen::Vector3d vec);
};
