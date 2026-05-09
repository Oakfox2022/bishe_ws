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
 * @file mathTypes.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief
 * @version 0.1
 * @date 2025-04-08
 *
 * @copyright Copyright (c) 2025
 *
 */

#include <eigen3/Eigen/Dense>
#include <sys/time.h>
#include <unistd.h>

/************************/
/******** Vector ********/
/************************/
// 2x1 Vector
using Vec2 = typename Eigen::Matrix<double, 2, 1>;

// 3x1 Vector
using Vec3 = typename Eigen::Matrix<double, 3, 1>;

// 4x1 Vector
using Vec4 = typename Eigen::Matrix<double, 4, 1>;

// 6x1 Vector
using Vec6 = typename Eigen::Matrix<double, 6, 1>;

// Quaternion
using Quat = typename Eigen::Matrix<double, 4, 1>;

// 4x1 Integer Vector
using VecInt4 = typename Eigen::Matrix<int, 4, 1>;

// 12x1 Vector
using Vec12 = typename Eigen::Matrix<double, 12, 1>;

// 18x1 Vector
using Vec18 = typename Eigen::Matrix<double, 18, 1>;

// Dynamic Length Vector
using VecX = typename Eigen::Matrix<double, Eigen::Dynamic, 1>;

/************************/
/******** Matrix ********/
/************************/
// Rotation Matrix
using RotMat = typename Eigen::Matrix<double, 3, 3>;

// Homogenous Matrix
using HomoMat = typename Eigen::Matrix<double, 4, 4>;

// 2x2 Matrix
using Mat2 = typename Eigen::Matrix<double, 2, 2>;

// 3x3 Matrix
using Mat3 = typename Eigen::Matrix<double, 3, 3>;

// 3x3 Identity Matrix
#define I3 Eigen::MatrixXd::Identity(3, 3)

// 3x4 Matrix, each column is a 3x1 vector
using Vec34 = typename Eigen::Matrix<double, 3, 4>;

// 6x6 Matrix
using Mat6 = typename Eigen::Matrix<double, 6, 6>;

// 12x12 Matrix
using Mat12 = typename Eigen::Matrix<double, 12, 12>;

// 12x12 Identity Matrix
#define I12 Eigen::MatrixXd::Identity(12, 12)

// 18x18 Identity Matrix
#define I18 Eigen::MatrixXd::Identity(18, 18)

// Dynamic Size Matrix
using MatX = typename Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>;

/************************/
/****** Functions *******/
/************************/
inline Vec34 vec12ToVec34(Vec12 vec12)
{
    Vec34 vec34;
    for (int i(0); i < 4; ++i)
    {
        vec34.col(i) = vec12.segment(3 * i, 3);
    }
    return vec34;
}

inline Vec12 vec34ToVec12(Vec34 vec34)
{
    Vec12 vec12;
    for (int i(0); i < 4; ++i)
    {
        vec12.segment(3 * i, 3) = vec34.col(i);
    }
    return vec12;
}

/**
 * @brief 获取系统时间戳（微秒us）
 *
 * @return long long
 */
inline long long getSystemTime()
{
    struct timeval t;
    gettimeofday(&t, NULL);
    return 1000000 * t.tv_sec + t.tv_usec;
}

/**
 * @brief 数据归一化
 *
 * @param input
 * @param min
 * @param max
 * @return double
 */
inline double uniformization(double input, double min, double max)
{
    if (std::abs(input) < min)
        return 0.0;

    if (input > max)
        input = max;
    else if (input < -max)
        input = -max;

    return input;
}

/**
 * @brief 数据限幅
 *
 * @param input [-1,1]
 * @param min
 * @param max
 * @return double
 */
inline double limitations(double input, double min, double max)
{
    if (input > 1.0)
        input = 1.0;
    else if (input < -1.0)
        input = -1.0;

    if (input > 0)
        input = max * input;
    else if (min <= 0)
        input = -min * input;

    if (input < min)
        input = min;
    else if (input > max)
        input = max;

    return input;
}