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
 * @file legs.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief 机器人腿部控制器
 * @version 0.1
 * @date 2025-03-06
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "robot/legs.hpp"
#include <iostream>

/**
 * @brief Construct a new Legs:: Legs object
 *
 * @param leg 腿编号，0-3，分别对应FR,FL,BR,BL
 * @param linkAbad 侧摆关节连杆长度: 控制左右方向上的开合,
 * @param linkHip 髋关节连杆长度: 控制前后方向上的摆动
 * @param linkKnee 膝关节连杆长度: 决定腿的最大伸展距离
 * @param pHip2B 髋关节相对于原点的位置
 */
Legs::Legs(int leg, float linkAbad, float linkHip, float linkKnee, Vec3 pHip2B)
    : lenLinkAbad(linkAbad), // Link_FL_Hip → Link_FL_Thigh
      lenLinkHip(linkHip),   // Link_FL_Thigh → Link_FL_Calf
      lenLinkKnee(linkKnee), // Link_FL_Calf → Link_FL_Foot
      posHip2Body(pHip2B)
{
    if (leg == 0 || leg == 2)
        mirror = -1; // 右腿
    else if (leg == 1 || leg == 3)
        mirror = 1; // 左腿
    else
    {
        std::cout << "[ERROR] Leg ID error !!!!!!" << std::endl;
        exit(-1);
    }
}

/**
 * @brief 正运动学，计算髋关节到足端的位置
 *
 * @param q
 * @return Vec3
 */
Vec3 Legs::calcPEe2H(Vec3 q)
{
    float l1 = mirror * lenLinkAbad;
    float l2 = -lenLinkHip;
    float l3 = -lenLinkKnee;

    float s1 = std::sin(q(0));
    float s2 = std::sin(q(1));
    float s3 = std::sin(q(2));

    float c1 = std::cos(q(0));
    float c2 = std::cos(q(1));
    float c3 = std::cos(q(2));

    float c23 = c2 * c3 - s2 * s3;
    float s23 = s2 * c3 + c2 * s3;

    Vec3 pEe2H;

    pEe2H(0) = l3 * s23 + l2 * s2;
    pEe2H(1) = -l3 * s1 * c23 + l1 * c1 - l2 * c2 * s1;
    pEe2H(2) = l3 * c1 * c23 + l1 * s1 + l2 * c1 * c2;

    return pEe2H;
}

/**
 * @brief 正运动学
 *
 * @param q
 * @return Vec3
 */
Vec3 Legs::calcPEe2B(Vec3 q)
{
    return posHip2Body + calcPEe2H(q);
}

// Derivative Forward Kinematics
Vec3 Legs::calcVEe(Vec3 q, Vec3 qd)
{
    return calcJaco(q) * qd;
}

// Inverse Kinematics
Vec3 Legs::calcQ(Vec3 pEe, FrameType frame)
{
    Vec3 pEe2H;
    if (frame == FrameType::HIP)
        pEe2H = pEe;
    else if (frame == FrameType::BODY)
        pEe2H = pEe - posHip2Body;
    else
    {
        std::cout << "[ERROR] The frame of Legs::calcQ can only be HIP or BODY!" << std::endl;
        exit(-1);
    }

    float q1, q2, q3;
    Vec3 qResult;
    float px, py, pz;
    float b2y, b3z, b4z, a, b, c;

    px = pEe2H(0);
    py = pEe2H(1);
    pz = pEe2H(2);

    b2y = lenLinkAbad * mirror;
    b3z = -lenLinkHip;
    b4z = -lenLinkKnee;
    a = lenLinkAbad;
    c = sqrt(pow(px, 2) + pow(py, 2) + pow(pz, 2)); // whole length
    b = sqrt(pow(c, 2) - pow(a, 2));                // distance between shoulder and footpoint

    q1 = q1_ik(py, pz, b2y);
    q3 = q3_ik(b3z, b4z, b);
    q2 = q2_ik(q1, q3, px, py, pz, b3z, b4z);

    qResult(0) = q1;
    qResult(1) = q2;
    qResult(2) = q3;

    return qResult;
}

// Derivative Inverse Kinematics
Vec3 Legs::calcQd(Vec3 q, Vec3 vEe)
{
    return calcJaco(q).inverse() * vEe;
}

// Derivative Inverse Kinematics
Vec3 Legs::calcQd(Vec3 pEe, Vec3 vEe, FrameType frame)
{
    Vec3 q = calcQ(pEe, frame);
    return calcJaco(q).inverse() * vEe;
}

// Inverse Dynamics
Vec3 Legs::calcTau(Vec3 q, Vec3 force)
{
    return calcJaco(q).transpose() * force;
}

// Jacobian Matrix
Mat3 Legs::calcJaco(Vec3 q)
{
    Mat3 jaco;

    float l1 = lenLinkAbad * mirror;
    float l2 = -lenLinkHip;
    float l3 = -lenLinkKnee;

    float s1 = std::sin(q(0));
    float s2 = std::sin(q(1));
    float s3 = std::sin(q(2));

    float c1 = std::cos(q(0));
    float c2 = std::cos(q(1));
    float c3 = std::cos(q(2));

    float c23 = c2 * c3 - s2 * s3;
    float s23 = s2 * c3 + c2 * s3;
    jaco(0, 0) = 0;
    jaco(1, 0) = -l3 * c1 * c23 - l2 * c1 * c2 - l1 * s1;
    jaco(2, 0) = -l3 * s1 * c23 - l2 * c2 * s1 + l1 * c1;
    jaco(0, 1) = l3 * c23 + l2 * c2;
    jaco(1, 1) = l3 * s1 * s23 + l2 * s1 * s2;
    jaco(2, 1) = -l3 * c1 * s23 - l2 * c1 * s2;
    jaco(0, 2) = l3 * c23;
    jaco(1, 2) = l3 * s1 * s23;
    jaco(2, 2) = -l3 * c1 * s23;

    return jaco;
}

float Legs::q1_ik(float py, float pz, float l1)
{
    float q1;
    float L = sqrt(pow(py, 2) + pow(pz, 2) - pow(l1, 2));
    q1 = atan2(pz * l1 + py * L, py * l1 - pz * L);
    return q1;
}

float Legs::q3_ik(float b3z, float b4z, float b)
{
    float q3, temp;
    temp = (pow(b3z, 2) + pow(b4z, 2) - pow(b, 2)) / (2 * fabs(b3z * b4z));
    if (temp > 1)
        temp = 1;
    if (temp < -1)
        temp = -1;
    q3 = acos(temp);
    q3 = -(M_PI - q3); // 0~180
    return q3;
}

float Legs::q2_ik(float q1, float q3, float px, float py, float pz, float b3z, float b4z)
{
    float q2, a1, a2, m1, m2;

    a1 = py * sin(q1) - pz * cos(q1);
    a2 = px;
    m1 = b4z * sin(q3);
    m2 = b3z + b4z * cos(q3);
    q2 = atan2(m1 * a1 + m2 * a2, m1 * a2 - m2 * a1);
    return q2;
}
