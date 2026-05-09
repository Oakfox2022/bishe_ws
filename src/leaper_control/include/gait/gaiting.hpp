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
 * @file gaiting.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief 机器人步态生成器
 * @version 0.1
 * @date 2025-03-06
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "gait/waving.hpp"
#include "gait/footing.hpp"

/*cycloid gait*/
class Gaiting
{
public:
    Gaiting(Motions *mot);
    ~Gaiting();
    void setGait(Vec2 vxy, float yaw, float height);
    void run(Vec34 &feetPos, Vec34 &feetVel);
    Vec3 getFootPos(int i);
    Vec3 getFootVel(int i);
    void restart();

private:
    float cycloidXYPosition(float startXY, float endXY, float phase);
    float cycloidXYVelocity(float startXY, float endXY, float phase);
    float cycloidZPosition(float startZ, float height, float phase);
    float cycloidZVelocity(float height, float phase);

    Waving *waving;
    Estimator *estimator;
    Vec4 *phases, phasePast;
    VecInt4 *contacts;
    QuadRobot *robotModel;

    Footing *footing;
    float gaitHeight, dYawGoal;
    Vec2 vxyGoal;
    Vec34 startPos, endPos, pastPos;
    bool initialized;
};
