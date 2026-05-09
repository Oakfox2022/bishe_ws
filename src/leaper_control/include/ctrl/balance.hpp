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
 * @file balance.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief 平衡控制
 * @version 0.1
 * @date 2025-04-08
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "utils/mathTypes.hpp"
#include "robot/quadprog.hpp"
#include "robot/quadrobot.hpp"

class Balancing
{
public:
    Balancing(QuadRobot *robModel);
    Vec34 calF(Vec3 ddPcd, Vec3 dWbd, RotMat rotM, Vec34 feetPos2B, VecInt4 contact);

private:
    void calMatrixA(Vec34 feetPos2B, RotMat rotM);
    void calVectorBd(Vec3 ddPcd, Vec3 dWbd, RotMat rotM);
    void calConstraints(VecInt4 contact);
    void solveQP();

    double robotMass; // 机器人质量
    Mat3 robotIb;
    Mat6 sMat;
    double alphas;
    double betas;
    Mat12 gMat, wMat, uMat;

    Vec6 _bd;
    Vec3 gravity;
    Vec3 robotPcb;
    Vec12 _F, fprev, _g0T;

    Eigen::MatrixXd _CE, _CI;
    Eigen::VectorXd _ce0, _ci0;
    Eigen::Matrix<double, 6, 12> _A;
    Eigen::Matrix<double, 5, 3> fricMat;

    quadprogpp::Matrix<double> G, CE, CI;
    quadprogpp::Vector<double> g0, ce0, ci0, x;
};
