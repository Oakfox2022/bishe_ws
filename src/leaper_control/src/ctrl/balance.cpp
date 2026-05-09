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

#include "ctrl/balance.hpp"
#include "utils/mathTools.hpp"

Balancing::Balancing(QuadRobot *robModel)
{
    robotMass = robModel->getRobMass();
    robotPcb = robModel->getPcb();
    robotIb = robModel->getRobInertial();

    gravity << 0, 0, -9.81;  // 重力加速度
    alphas = 0.0001;         // 摩擦相关惩罚（越小越松）
    betas = 0.25;            // 总体损失函数惩罚系数（越大越重视tracking,觉得控制器“不够硬”可以↑）
    double ratioFric = 0.45; // 摩擦锥限制 0.5
    fricMat << 1, 0, ratioFric,
        -1, 0, ratioFric,
        0, 1, ratioFric,
        0, -1, ratioFric,
        0, 0, 1;

    // 二次规划权重矩阵（QP）
    Vec6 s;
    Vec12 w, u;

    // 状态误差权重矩阵: x, y, z, roll, pitch, yaw
    s << 20, 20, 30, 450, 550, 450; // 20, 20, 50, 450, 450, 450;

    // 接触力的惩罚项: FR FL BR BL
    w << 5, 5, 3,
        5, 5, 3,
        8, 8, 4,
        8, 8, 4; // 10, 10, 4, 10, 10, 4, 10, 10, 4, 10, 10, 4;

    // 控制输入变化惩罚项: FR FL BR BL
    u << 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3;
    sMat = s.asDiagonal(); // 期望身体状态误差权重（位置、速度、角度）
    wMat = w.asDiagonal(); // 接触力大小惩罚项（抑制力过大）
    uMat = u.asDiagonal(); // 控制量变化率惩罚项（抑制过猛变化）
    fprev.setZero();
}

/**
 * @brief 计算足端平衡控制力矩
 *
 * @param ddPcd
 * @param dWbd
 * @param rotM
 * @param feetPos2B
 * @param contact
 * @return Vec34
 */
Vec34 Balancing::calF(Vec3 ddPcd, Vec3 dWbd, RotMat rotM, Vec34 feetPos2B, VecInt4 contact)
{
    calMatrixA(feetPos2B, rotM);
    calVectorBd(ddPcd, dWbd, rotM);
    calConstraints(contact);

    gMat = _A.transpose() * sMat * _A + alphas * wMat + betas * uMat;
    _g0T = -_bd.transpose() * sMat * _A - betas * fprev.transpose() * uMat;

    solveQP(); // 求解二次规划

    fprev = _F;
    return vec12ToVec34(_F);
}

void Balancing::calMatrixA(Vec34 feetPos2B, RotMat rotM)
{
    for (int i(0); i < 4; ++i)
    {
        _A.block(0, 3 * i, 3, 3) = I3;
        _A.block(3, 3 * i, 3, 3) = skew(feetPos2B.col(i) - rotM * robotPcb);
    }
}

void Balancing::calVectorBd(Vec3 ddPcd, Vec3 dWbd, RotMat rotM)
{
    _bd.head(3) = robotMass * (ddPcd - gravity);
    _bd.tail(3) = (rotM * robotIb * rotM.transpose()) * dWbd;
}

void Balancing::calConstraints(VecInt4 contact)
{
    int contactLegNum = 0;
    for (int i(0); i < 4; ++i)
    {
        if (contact(i) == 1)
        {
            contactLegNum += 1;
        }
    }

    _CI.resize(5 * contactLegNum, 12);
    _ci0.resize(5 * contactLegNum);
    _CE.resize(3 * (4 - contactLegNum), 12);
    _ce0.resize(3 * (4 - contactLegNum));

    _CI.setZero();
    _ci0.setZero();
    _CE.setZero();
    _ce0.setZero();

    int ceID = 0;
    int ciID = 0;
    for (int i(0); i < 4; ++i)
    {
        if (contact(i) == 1)
        {
            _CI.block(5 * ciID, 3 * i, 5, 3) = fricMat;
            ++ciID;
        }
        else
        {
            _CE.block(3 * ceID, 3 * i, 3, 3) = I3;
            ++ceID;
        }
    }
}

/**
 * @brief 求解二次规划
 *
 */
void Balancing::solveQP()
{
    int n = _F.size();
    int m = _ce0.size();
    int p = _ci0.size();

    G.resize(n, n);
    CE.resize(n, m);
    CI.resize(n, p);
    g0.resize(n);
    ce0.resize(m);
    ci0.resize(p);
    x.resize(n);

    for (int i = 0; i < n; ++i)
    {
        for (int j = 0; j < n; ++j)
            G[i][j] = gMat(i, j);
    }
    for (int i = 0; i < n; ++i)
    {
        for (int j = 0; j < m; ++j)
            CE[i][j] = (_CE.transpose())(i, j);
    }
    for (int i = 0; i < n; ++i)
    {
        for (int j = 0; j < p; ++j)
            CI[i][j] = (_CI.transpose())(i, j);
    }
    for (int i = 0; i < n; ++i)
        g0[i] = _g0T[i];
    for (int i = 0; i < m; ++i)
        ce0[i] = _ce0[i];
    for (int i = 0; i < p; ++i)
        ci0[i] = _ci0[i];
    solve_quadprog(G, g0, CE, ce0, CI, ci0, x);
    for (int i = 0; i < n; ++i)
        _F[i] = x[i];
}