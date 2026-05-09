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
 * @file legs.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief 机器人腿部控制器
 * @version 0.1
 * @date 2025-03-06
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "utils/mathTypes.hpp"
#include "utils/mybot.hpp"

class Legs
{
public:
    Legs(int leg, float linkAbad, float linkHip, float linkKnee, Vec3 pHip2B);
    ~Legs() {}
    Vec3 calcPEe2H(Vec3 q);
    Vec3 calcPEe2B(Vec3 q);
    Vec3 calcVEe(Vec3 q, Vec3 qd);
    Vec3 calcQ(Vec3 pEe, FrameType frame);
    Vec3 calcQd(Vec3 q, Vec3 vEe);
    Vec3 calcQd(Vec3 pEe, Vec3 vEe, FrameType frame);
    Vec3 calcTau(Vec3 q, Vec3 force);
    Mat3 calcJaco(Vec3 q);
    Vec3 getHip2B() { return posHip2Body; }

protected:
    float q1_ik(float py, float pz, float b2y);
    float q3_ik(float b3z, float b4z, float b);
    float q2_ik(float q1, float q3, float px,
                float py, float pz, float b3z, float b4z);
    float mirror;
    const float lenLinkAbad, lenLinkHip, lenLinkKnee;
    const Vec3 posHip2Body;
};

class RobotLegs : public Legs
{
public:
    // Hip→Thigh  Thigh→Calf  Calf→Foot
    RobotLegs(const int leg, const Vec3 pHip2B) : Legs(leg, 0.1118, 0.234, 0.2216, pHip2B) {}
    ~RobotLegs() {}
};
