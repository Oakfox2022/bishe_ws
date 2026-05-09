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

#include "gait/gaiting.hpp"

Gaiting::Gaiting(Motions *mot)
    : waving(mot->waving),
      estimator(mot->estimator),
      phases(mot->phase),
      contacts(mot->contact),
      robotModel(mot->robotModel)
{
    footing = new Footing(mot);
    initialized = true;
}

Gaiting::~Gaiting() {}

void Gaiting::setGait(Vec2 vxy, float yaw, float height)
{
    vxyGoal = vxy;
    dYawGoal = yaw;
    gaitHeight = height;
}

void Gaiting::restart()
{
    initialized = true;
    vxyGoal.setZero();
}

void Gaiting::run(Vec34 &feetPos, Vec34 &feetVel)
{
    if (initialized)
    {
        startPos = estimator->getFeetPos();
        initialized = false;
    }

    for (int i(0); i < 4; ++i)
    {
        if ((*contacts)(i) == 1)
        {
            if ((*phases)(i) < 0.5)
            {
                startPos.col(i) = estimator->getFootPos(i);
            }
            feetPos.col(i) = startPos.col(i);
            feetVel.col(i).setZero();
        }
        else
        {
            endPos.col(i) = footing->calFootPos(i, vxyGoal, dYawGoal, (*phases)(i));

            feetPos.col(i) = getFootPos(i);
            feetVel.col(i) = getFootVel(i);
        }
    }
    pastPos = feetPos;
    phasePast = *phases;
}

Vec3 Gaiting::getFootPos(int i)
{
    Vec3 footPos;
    footPos(0) = cycloidXYPosition(startPos.col(i)(0), endPos.col(i)(0), (*phases)(i));
    footPos(1) = cycloidXYPosition(startPos.col(i)(1), endPos.col(i)(1), (*phases)(i));
    footPos(2) = cycloidZPosition(startPos.col(i)(2), gaitHeight, (*phases)(i));

    return footPos;
}

Vec3 Gaiting::getFootVel(int i)
{
    Vec3 footVel;
    footVel(0) = cycloidXYVelocity(startPos.col(i)(0), endPos.col(i)(0), (*phases)(i));
    footVel(1) = cycloidXYVelocity(startPos.col(i)(1), endPos.col(i)(1), (*phases)(i));
    footVel(2) = cycloidZVelocity(gaitHeight, (*phases)(i));

    return footVel;
}

float Gaiting::cycloidXYPosition(float start, float end, float phase)
{
    float phasePI = 2 * M_PI * phase;
    return (end - start) * (phasePI - sin(phasePI)) / (2 * M_PI) + start;
}

float Gaiting::cycloidXYVelocity(float start, float end, float phase)
{
    float phasePI = 2 * M_PI * phase;
    return (end - start) * (1 - cos(phasePI)) / waving->getTswing();
}

float Gaiting::cycloidZPosition(float start, float h, float phase)
{
    float phasePI = 2 * M_PI * phase;
    return h * (1 - cos(phasePI)) / 2 + start;
}

float Gaiting::cycloidZVelocity(float h, float phase)
{
    float phasePI = 2 * M_PI * phase;
    return h * M_PI * sin(phasePI) / waving->getTswing();
}