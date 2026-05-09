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
 * @file mpc.cpp
 * @author Leo (liaotengjun@saishukeji.com)
 * @brief
 * @version 0.1
 * @date 2025-05-12
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "ctrl/mpc.hpp"

ConvexMpc::ConvexMpc(Eigen::VectorXd &q_weights_, Eigen::VectorXd &r_weights_)
{
    mu = 0.45; // 0.3;
    fz_min = 0.0;
    fz_max = 0.0;

    // reserve size for sparse matrix
    Q_sparse = Eigen::SparseMatrix<double>(MPC_STATE_DIM * MPC_PLAN_HORIZON, MPC_STATE_DIM * MPC_PLAN_HORIZON);
    R_sparse = Eigen::SparseMatrix<double>(MPC_NUM_DOF * MPC_PLAN_HORIZON, MPC_NUM_DOF * MPC_PLAN_HORIZON);

    q_weights_mpc.resize(MPC_STATE_DIM * MPC_PLAN_HORIZON);
    for (int i = 0; i < MPC_PLAN_HORIZON; ++i)
    {
        q_weights_mpc.segment(i * MPC_STATE_DIM, MPC_STATE_DIM) = q_weights_;
    }
    Q.diagonal() = 2 * q_weights_mpc;
    for (int i = 0; i < MPC_STATE_DIM * MPC_PLAN_HORIZON; ++i)
    {
        Q_sparse.insert(i, i) = 2 * q_weights_mpc(i);
    }

    r_weights_mpc.resize(MPC_NUM_DOF * MPC_PLAN_HORIZON);
    for (int i = 0; i < MPC_PLAN_HORIZON; ++i)
    {
        r_weights_mpc.segment(i * MPC_NUM_DOF, MPC_NUM_DOF) = r_weights_;
    }
    R.diagonal() = 2 * r_weights_mpc;
    for (int i = 0; i < MPC_NUM_DOF * MPC_PLAN_HORIZON; ++i)
    {
        R_sparse.insert(i, i) = 2 * r_weights_mpc(i);
    }

    linear_constraints.resize(MPC_CONSTRAINT_DIM * MPC_PLAN_HORIZON, MPC_NUM_DOF * MPC_PLAN_HORIZON);
    for (int i = 0; i < MPC_NUM_LEG * MPC_PLAN_HORIZON; ++i)
    {
        linear_constraints.insert(0 + 5 * i, 0 + 3 * i) = 1;
        linear_constraints.insert(1 + 5 * i, 0 + 3 * i) = 1;
        linear_constraints.insert(2 + 5 * i, 1 + 3 * i) = 1;
        linear_constraints.insert(3 + 5 * i, 1 + 3 * i) = 1;
        linear_constraints.insert(4 + 5 * i, 2 + 3 * i) = 1;

        linear_constraints.insert(0 + 5 * i, 2 + 3 * i) = mu;
        linear_constraints.insert(1 + 5 * i, 2 + 3 * i) = -mu;
        linear_constraints.insert(2 + 5 * i, 2 + 3 * i) = mu;
        linear_constraints.insert(3 + 5 * i, 2 + 3 * i) = -mu;
    }
}

void ConvexMpc::reset()
{

    A_mat_c.setZero();
    B_mat_c.setZero();
    // B_mat_c_list.setZero();
    // AB_mat_c.setZero();

    A_mat_d.setZero();
    B_mat_d.setZero();
    B_mat_d_list.setZero();

    // AB_mat_d.setZero();
    A_qp.setZero();
    B_qp.setZero();
    gradient.setZero();
    lb.setZero();
    ub.setZero();
}

void ConvexMpc::calculate_A_mat_c(Eigen::Vector3d root_euler)
{

    double cos_yaw = cos(root_euler[2]);
    double sin_yaw = sin(root_euler[2]);

    Eigen::Matrix3d ang_vel_to_rpy_rate;

    ang_vel_to_rpy_rate << cos_yaw, sin_yaw, 0,
        -sin_yaw, cos_yaw, 0,
        0, 0, 1;

    A_mat_c.block<3, 3>(0, 6) = ang_vel_to_rpy_rate;
    A_mat_c.block<3, 3>(3, 9) = Eigen::Matrix3d::Identity();
    A_mat_c(11, MPC_NUM_DOF) = 1;
}

void ConvexMpc::calculate_B_mat_c(double robot_mass, const Eigen::Matrix3d &a1_trunk_inertia, Eigen::Matrix3d root_rot_mat,
                                  Eigen::Matrix<double, 3, MPC_NUM_LEG> foot_pos)
{
    // we need to calculate MPC_PLAN_HORIZON B matrices
    Eigen::Matrix3d a1_trunk_inertia_world;
    a1_trunk_inertia_world = root_rot_mat * a1_trunk_inertia * root_rot_mat.transpose();
    for (int i = 0; i < MPC_NUM_LEG; ++i)
    {
        B_mat_c.block<3, 3>(6, 3 * i) =
            a1_trunk_inertia_world.inverse() * skew(foot_pos.block<3, 1>(0, i));
        B_mat_c.block<3, 3>(9, 3 * i) =
            (1 / robot_mass) * Eigen::Matrix3d::Identity();
    }
}

void ConvexMpc::state_space_discretization(double dt)
{
    // simplified exp
    // TODO: this function is not necessary because A is actually sparse
    // AB_mat_d = (dt * AB_mat_c).exp();
    A_mat_d = Eigen::Matrix<double, MPC_STATE_DIM, MPC_STATE_DIM>::Identity() + A_mat_c * dt;
    B_mat_d = B_mat_c * dt;
}

void ConvexMpc::calculate_qp_mats(MpcStates &state)
{
    // standard QP formulation
    // minimize 1/2 * x' * P * x + q' * x
    // subject to lb <= Ac * x <= ub
    // P: hessian
    // q: gradient
    // Ac: linear constraints

    // A_qp = [A,
    //         A^2,
    //         A^3,
    //         ...
    //         A^k]'

    // B_qp = [A^0*B(0),
    //         A^1*B(0),     B(1),
    //         A^2*B(0),     A*B(1),       B(2),
    //         ...
    //         A^(k-1)*B(0), A^(k-2)*B(1), A^(k-3)*B(2), ... B(k-1)]

    // calculate A_qp and B_qp
    Eigen::Matrix<double, MPC_STATE_DIM, MPC_NUM_DOF> tmp_mtx;

    // keep A_qp as a storage list
    for (int i = 0; i < MPC_PLAN_HORIZON; ++i)
    {
        if (i == 0)
        {
            A_qp.block<MPC_STATE_DIM, MPC_STATE_DIM>(MPC_STATE_DIM * i, 0) = A_mat_d;
        }
        else
        {
            A_qp.block<MPC_STATE_DIM, MPC_STATE_DIM>(MPC_STATE_DIM * i, 0) =
                A_qp.block<MPC_STATE_DIM, MPC_STATE_DIM>(MPC_STATE_DIM * (i - 1), 0) * A_mat_d;
        }
        for (int j = 0; j < i + 1; ++j)
        {
            if (i - j == 0)
            {
                B_qp.block<MPC_STATE_DIM, MPC_NUM_DOF>(MPC_STATE_DIM * i, MPC_NUM_DOF * j) =
                    B_mat_d_list.block<MPC_STATE_DIM, MPC_NUM_DOF>(j * MPC_STATE_DIM, 0);
            }
            else
            {
                B_qp.block<MPC_STATE_DIM, MPC_NUM_DOF>(MPC_STATE_DIM * i, MPC_NUM_DOF * j) =
                    A_qp.block<MPC_STATE_DIM, MPC_STATE_DIM>(MPC_STATE_DIM * (i - j - 1), 0) * B_mat_d_list.block<MPC_STATE_DIM, MPC_NUM_DOF>(j * MPC_STATE_DIM, 0);
            }
        }
    }

    // calculate hessian
    Eigen::Matrix<double, MPC_NUM_DOF * MPC_PLAN_HORIZON, MPC_NUM_DOF * MPC_PLAN_HORIZON> dense_hessian;
    dense_hessian = (B_qp.transpose() * Q * B_qp);
    dense_hessian += R;
    hessian = dense_hessian.sparseView();

    // calculate gradient
    Eigen::Matrix<double, 13 * MPC_PLAN_HORIZON, 1> tmp_vec = A_qp * state.robotStates;
    tmp_vec -= state.robotStatesGoal; // 机器人当前状态与目标状态的差值
    gradient = B_qp.transpose() * Q * tmp_vec;

    // calculate lower bound and upper bound
    fz_min = 0;
    fz_max = 180;

    Eigen::VectorXd lb_one_horizon(MPC_CONSTRAINT_DIM);
    Eigen::VectorXd ub_one_horizon(MPC_CONSTRAINT_DIM);
    for (int i = 0; i < MPC_NUM_LEG; ++i)
    {
        lb_one_horizon.segment<5>(i * 5) << 0,
            -OsqpEigen::INFTY,
            0,
            -OsqpEigen::INFTY,
            fz_min * state.contacts(i);
        ub_one_horizon.segment<5>(i * 5) << OsqpEigen::INFTY,
            0,
            OsqpEigen::INFTY,
            0,
            fz_max * state.contacts(i);
    }

    for (int i = 0; i < MPC_PLAN_HORIZON; ++i)
    {
        lb.segment<MPC_CONSTRAINT_DIM>(i * MPC_CONSTRAINT_DIM) = lb_one_horizon;
        ub.segment<MPC_CONSTRAINT_DIM>(i * MPC_CONSTRAINT_DIM) = ub_one_horizon;
    }
}

Eigen::Matrix3d ConvexMpc::skew(Eigen::Vector3d vec)
{
    Eigen::Matrix3d rst;
    rst.setZero();
    rst << 0, -vec(2), vec(1),
        vec(2), 0, -vec(0),
        -vec(1), vec(0), 0;
    return rst;
}
