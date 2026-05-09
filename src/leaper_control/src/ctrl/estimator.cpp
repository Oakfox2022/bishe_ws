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
 * @file estimator.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief 状态估计器
 * @version 0.1
 * @date 2025-04-08
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "ctrl/estimator.hpp"
#include "utils/mathTools.hpp"
#include "utils/mybot.hpp"

Estimator::Estimator(QuadRobot *model, RobotState *states, VecInt4 *contact, Vec4 *phase, double dt)
    : robotModel(model),
      robotState(states),
      contacts(contact),
      phases(phase)
{
    dealtaTime = dt;
    for (int i(0); i < qDig.rows(); ++i)
    {
        if (i < 3)
            qDig(i) = 0.001; // 0.0003;
        else if (i < 6)
            qDig(i) = 0.001; // 0.0003;
        else
            qDig(i) = 0.01;
    }

    _g << 0, 0, -9.81;
    _largeVariance = 100;

    _xhat.setZero();
    _u.setZero();
    _A.setZero();
    _A.block(0, 0, 3, 3) = I3;
    _A.block(0, 3, 3, 3) = I3 * dealtaTime;
    _A.block(3, 3, 3, 3) = I3;
    _A.block(6, 6, 12, 12) = I12;
    _B.setZero();
    _B.block(3, 0, 3, 3) = I3 * dealtaTime;
    _C.setZero();
    _C.block(0, 0, 3, 3) = -I3;
    _C.block(3, 0, 3, 3) = -I3;
    _C.block(6, 0, 3, 3) = -I3;
    _C.block(9, 0, 3, 3) = -I3;
    _C.block(12, 3, 3, 3) = -I3;
    _C.block(15, 3, 3, 3) = -I3;
    _C.block(18, 3, 3, 3) = -I3;
    _C.block(21, 3, 3, 3) = -I3;
    _C.block(0, 6, 12, 12) = I12;
    _C(24, 8) = 1;
    _C(25, 11) = 1;
    _C(26, 14) = 1;
    _C(27, 17) = 1;
    _P.setIdentity();
    _P = _largeVariance * _P;

    _RInit << 0.008, 0.012, -0.000, -0.009, 0.012, 0.000, 0.009, -0.009, -0.000, -0.009, -0.009, 0.000, -0.000, 0.000, -0.000, 0.000, -0.000, -0.001, -0.002, 0.000, -0.000, -0.003, -0.000, -0.001, 0.000, 0.000, 0.000, 0.000,
        0.012, 0.019, -0.001, -0.014, 0.018, -0.000, 0.014, -0.013, -0.000, -0.014, -0.014, 0.001, -0.001, 0.001, -0.001, 0.000, 0.000, -0.001, -0.003, 0.000, -0.001, -0.004, -0.000, -0.001, 0.000, 0.000, 0.000, 0.000,
        -0.000, -0.001, 0.001, 0.001, -0.001, 0.000, -0.000, 0.000, -0.000, 0.001, 0.000, -0.000, 0.000, -0.000, 0.000, 0.000, -0.000, -0.000, 0.000, -0.000, -0.000, -0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000,
        -0.009, -0.014, 0.001, 0.010, -0.013, 0.000, -0.010, 0.010, 0.000, 0.010, 0.010, -0.000, 0.001, 0.000, 0.000, 0.001, -0.000, 0.001, 0.002, -0.000, 0.000, 0.003, 0.000, 0.001, 0.000, 0.000, 0.000, 0.000,
        0.012, 0.018, -0.001, -0.013, 0.018, -0.000, 0.013, -0.013, -0.000, -0.013, -0.013, 0.001, -0.001, 0.000, -0.001, 0.000, 0.001, -0.001, -0.003, 0.000, -0.001, -0.004, -0.000, -0.001, 0.000, 0.000, 0.000, 0.000,
        0.000, -0.000, 0.000, 0.000, -0.000, 0.001, 0.000, 0.000, -0.000, 0.000, 0.000, -0.000, -0.000, 0.000, -0.000, 0.000, 0.000, 0.000, -0.000, -0.000, -0.000, -0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000,
        0.009, 0.014, -0.000, -0.010, 0.013, 0.000, 0.010, -0.010, -0.000, -0.010, -0.010, 0.000, -0.001, 0.000, -0.001, 0.000, -0.000, -0.001, -0.001, 0.000, -0.000, -0.003, -0.000, -0.001, 0.000, 0.000, 0.000, 0.000,
        -0.009, -0.013, 0.000, 0.010, -0.013, 0.000, -0.010, 0.009, 0.000, 0.010, 0.010, -0.000, 0.001, -0.000, 0.000, -0.000, 0.000, 0.001, 0.002, 0.000, 0.000, 0.003, 0.000, 0.001, 0.000, 0.000, 0.000, 0.000,
        -0.000, -0.000, -0.000, 0.000, -0.000, -0.000, -0.000, 0.000, 0.001, 0.000, 0.000, 0.000, 0.000, -0.000, 0.000, -0.000, 0.000, -0.000, 0.000, -0.000, 0.000, 0.000, -0.000, -0.000, 0.000, 0.000, 0.000, 0.000,
        -0.009, -0.014, 0.001, 0.010, -0.013, 0.000, -0.010, 0.010, 0.000, 0.010, 0.010, -0.000, 0.001, 0.000, 0.000, -0.000, -0.000, 0.001, 0.002, -0.000, 0.000, 0.003, 0.000, 0.001, 0.000, 0.000, 0.000, 0.000,
        -0.009, -0.014, 0.000, 0.010, -0.013, 0.000, -0.010, 0.010, 0.000, 0.010, 0.010, -0.000, 0.001, -0.000, 0.000, -0.000, 0.000, 0.001, 0.002, -0.000, 0.000, 0.003, 0.001, 0.001, 0.000, 0.000, 0.000, 0.000,
        0.000, 0.001, -0.000, -0.000, 0.001, -0.000, 0.000, -0.000, 0.000, -0.000, -0.000, 0.001, 0.000, -0.000, -0.000, -0.000, 0.000, 0.000, -0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000,
        -0.000, -0.001, 0.000, 0.001, -0.001, -0.000, -0.001, 0.001, 0.000, 0.001, 0.001, 0.000, 1.708, 0.048, 0.784, 0.062, 0.042, 0.053, 0.077, 0.001, -0.061, 0.046, -0.019, -0.029, 0.000, 0.000, 0.000, 0.000,
        0.000, 0.001, -0.000, 0.000, 0.000, 0.000, 0.000, -0.000, -0.000, 0.000, -0.000, -0.000, 0.048, 5.001, -1.631, -0.036, 0.144, 0.040, 0.036, 0.016, -0.051, -0.067, -0.024, -0.005, 0.000, 0.000, 0.000, 0.000,
        -0.000, -0.001, 0.000, 0.000, -0.001, -0.000, -0.001, 0.000, 0.000, 0.000, 0.000, -0.000, 0.784, -1.631, 1.242, 0.057, -0.037, 0.018, 0.034, -0.017, -0.015, 0.058, -0.021, -0.029, 0.000, 0.000, 0.000, 0.000,
        0.000, 0.000, 0.000, 0.001, 0.000, 0.000, 0.000, -0.000, -0.000, -0.000, -0.000, -0.000, 0.062, -0.036, 0.057, 6.228, -0.014, 0.932, 0.059, 0.053, -0.069, 0.148, 0.015, -0.031, 0.000, 0.000, 0.000, 0.000,
        -0.000, 0.000, -0.000, -0.000, 0.001, 0.000, -0.000, 0.000, 0.000, -0.000, 0.000, 0.000, 0.042, 0.144, -0.037, -0.014, 3.011, 0.986, 0.076, 0.030, -0.052, -0.027, 0.057, 0.051, 0.000, 0.000, 0.000, 0.000,
        -0.001, -0.001, -0.000, 0.001, -0.001, 0.000, -0.001, 0.001, -0.000, 0.001, 0.001, 0.000, 0.053, 0.040, 0.018, 0.932, 0.986, 0.885, 0.090, 0.044, -0.055, 0.057, 0.051, -0.003, 0.000, 0.000, 0.000, 0.000,
        -0.002, -0.003, 0.000, 0.002, -0.003, -0.000, -0.001, 0.002, 0.000, 0.002, 0.002, -0.000, 0.077, 0.036, 0.034, 0.059, 0.076, 0.090, 6.230, 0.139, 0.763, 0.013, -0.019, -0.024, 0.000, 0.000, 0.000, 0.000,
        0.000, 0.000, -0.000, -0.000, 0.000, -0.000, 0.000, 0.000, -0.000, -0.000, -0.000, 0.000, 0.001, 0.016, -0.017, 0.053, 0.030, 0.044, 0.139, 3.130, -1.128, -0.010, 0.131, 0.018, 0.000, 0.000, 0.000, 0.000,
        -0.000, -0.001, -0.000, 0.000, -0.001, -0.000, -0.000, 0.000, 0.000, 0.000, 0.000, 0.000, -0.061, -0.051, -0.015, -0.069, -0.052, -0.055, 0.763, -1.128, 0.866, -0.022, -0.053, 0.007, 0.000, 0.000, 0.000, 0.000,
        -0.003, -0.004, -0.000, 0.003, -0.004, -0.000, -0.003, 0.003, 0.000, 0.003, 0.003, 0.000, 0.046, -0.067, 0.058, 0.148, -0.027, 0.057, 0.013, -0.010, -0.022, 2.437, -0.102, 0.938, 0.000, 0.000, 0.000, 0.000,
        -0.000, -0.000, 0.000, 0.000, -0.000, 0.000, -0.000, 0.000, -0.000, 0.000, 0.001, 0.000, -0.019, -0.024, -0.021, 0.015, 0.057, 0.051, -0.019, 0.131, -0.053, -0.102, 4.944, 1.724, 0.000, 0.000, 0.000, 0.000,
        -0.001, -0.001, 0.000, 0.001, -0.001, 0.000, -0.001, 0.001, -0.000, 0.001, 0.001, 0.000, -0.029, -0.005, -0.029, -0.031, 0.051, -0.003, -0.024, 0.018, 0.007, 0.938, 1.724, 1.569, 0.000, 0.000, 0.000, 0.000,
        0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 1.0, 0.000, 0.000, 0.000,
        0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 1.0, 0.000, 0.000,
        0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 1.0, 0.000,
        0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 1.0;

    // 观测输入误差加权矩阵(EKF) roll（291）、pitch（40）、yaw（230）
    // _Cu << 291.280, 12.599, 150.973,
    //     12.599, 40.022, 79.142,
    //     150.973, 79.142, 230.733;
    _Cu << 280, 0, 80,
        0, 150, 40,
        80, 40, 250;

    _QInit = qDig.asDiagonal();
    // _QInit += _B * _Cu * _B.transpose();

    Eigen::Matrix<double, 28, 1> _Rdiag;
    for (int i = 0; i < 28; i++)
        if (i < 12)
            _Rdiag[i] = 0.02;
        else if (i < 24)
            _Rdiag[i] = 3;
        else
            _Rdiag[i] = 1;

    _RInit = _Rdiag.asDiagonal();

    lowPassFilter.resize(3);
    lowPassFilter[0] = std::make_shared<LowPassing>(dealtaTime, 3.0);
    lowPassFilter[1] = std::make_shared<LowPassing>(dealtaTime, 3.0);
    lowPassFilter[2] = std::make_shared<LowPassing>(dealtaTime, 3.0);
}

Estimator::~Estimator() {}

void Estimator::run()
{
    _feetH.setZero();
    _feetPosGlobalKine = robotModel->getFeet2BPositions(*robotState, FrameType::GLOBAL);
    _feetVelGlobalKine = robotModel->getFeet2BVelocities(*robotState, FrameType::GLOBAL);

    _Q = _QInit;
    _R = _RInit;

    for (int i(0); i < 4; ++i)
    {
        if ((*contacts)(i) == 0)
        {
            _Q.block(6 + 3 * i, 6 + 3 * i, 3, 3) = _largeVariance * I3;
            _R.block(12 + 3 * i, 12 + 3 * i, 3, 3) = _largeVariance * I3;
            _R(24 + i, 24 + i) = _largeVariance;
        }
        else
        {
            _trust = windowFunc((*phases)(i), 0.25);
            _Q.block(6 + 3 * i, 6 + 3 * i, 3, 3) = (1 + (1 - _trust) * _largeVariance) * _QInit.block(6 + 3 * i, 6 + 3 * i, 3, 3);
            _R.block(12 + 3 * i, 12 + 3 * i, 3, 3) = (1 + (1 - _trust) * _largeVariance) * _RInit.block(12 + 3 * i, 12 + 3 * i, 3, 3);
            _R(24 + i, 24 + i) = (1 + (1 - _trust) * _largeVariance) * _RInit(24 + i, 24 + i);
        }
        _feetPos2Body.segment(3 * i, 3) = _feetPosGlobalKine.col(i);
        _feetVel2Body.segment(3 * i, 3) = _feetVelGlobalKine.col(i);
    }

    _rotMatB2G = robotState->getRotMat();
    _u = _rotMatB2G * robotState->getAcc() + _g;
    _xhat = _A * _xhat + _B * _u;
    _yhat = _C * _xhat;
    _y << _feetPos2Body, _feetVel2Body, _feetH;

    _Ppriori = _A * _P * _A.transpose() + _Q;
    _S = _R + _C * _Ppriori * _C.transpose();
    _Slu = _S.lu();
    _Sy = _Slu.solve(_y - _yhat);
    _Sc = _Slu.solve(_C);
    _SR = _Slu.solve(_R);
    _STC = (_S.transpose()).lu().solve(_C);
    _IKC = I18 - _Ppriori * _C.transpose() * _Sc;

    _xhat += _Ppriori * _C.transpose() * _Sy;
    _P = _IKC * _Ppriori * _IKC.transpose() + _Ppriori * _C.transpose() * _SR * _STC * _Ppriori.transpose();

    // 低通滤波平滑速度
    // lowPassFilter[0]->addValue(_xhat(3));
    // lowPassFilter[1]->addValue(_xhat(4));
    // lowPassFilter[2]->addValue(_xhat(5));
    // _xhat(3) = lowPassFilter[0]->getValue();
    // _xhat(4) = lowPassFilter[1]->getValue();
    // _xhat(5) = lowPassFilter[2]->getValue();

    upOdometry(); // 更新里程计数据
}

Vec3 Estimator::getPosition()
{
    return _xhat.segment(0, 3);
}

Vec3 Estimator::getVelocity()
{
    return _xhat.segment(3, 3);
}

Vec3 Estimator::getFootPos(int i)
{
    return getPosition() + robotState->getRotMat() * robotModel->getFootPosition(*robotState, i, FrameType::BODY);
}

Vec34 Estimator::getFeetPos()
{
    Vec34 feetPos;
    for (int i(0); i < 4; ++i)
    {
        feetPos.col(i) = getFootPos(i);
    }
    return feetPos;
}

Vec34 Estimator::getFeetVel()
{
    Vec34 feetVel = robotModel->getFeet2BVelocities(*robotState, FrameType::GLOBAL);
    for (int i(0); i < 4; ++i)
    {
        feetVel.col(i) += getVelocity();
    }
    return feetVel;
}

Vec34 Estimator::getPosFeet2BGlobal()
{
    Vec34 feet2BPos;
    for (int i(0); i < 4; ++i)
    {
        feet2BPos.col(i) = getFootPos(i) - getPosition();
    }
    return feet2BPos;
}

/**
 * @brief 更新里程计数据
 *
 */
void Estimator::upOdometry()
{
    // 里程计话题
    msgOdom.header.frame_id = "odom";
    msgOdom.child_frame_id = "base_link";
    // msgOdom.header.stamp = rclcpp::Clock().now();
    msgOdom.pose.pose.position.x = _xhat(0);
    msgOdom.pose.pose.position.y = _xhat(1);
    msgOdom.pose.pose.position.z = _xhat(2);
    msgOdom.pose.pose.orientation.w = robotState->imu.quaternion[0];
    msgOdom.pose.pose.orientation.x = robotState->imu.quaternion[1];
    msgOdom.pose.pose.orientation.y = robotState->imu.quaternion[2];
    msgOdom.pose.pose.orientation.z = robotState->imu.quaternion[3];
    std::array<double, 36> covariancePose = {1e-9, 0, 0, 0, 0, 0,
                                             0, 1e-3, 1e-9, 0, 0, 0,
                                             0, 0, 1e6, 0, 0, 0,
                                             0, 0, 0, 1e6, 0, 0,
                                             0, 0, 0, 0, 1e6, 0,
                                             0, 0, 0, 0, 0, 1e-9};
    msgOdom.pose.covariance = covariancePose;
    Vec3 velBody = _rotMatB2G.transpose() * _xhat.segment(3, 3);
    Vec3 angBody = robotState->imu.getGyro();
    msgOdom.twist.twist.linear.x = velBody(0);
    msgOdom.twist.twist.linear.y = velBody(1);
    msgOdom.twist.twist.linear.z = velBody(2);
    msgOdom.twist.twist.angular.x = angBody(0);
    msgOdom.twist.twist.angular.y = angBody(1);
    msgOdom.twist.twist.angular.z = angBody(2);
    std::array<double, 36> covarianceTwist = {1e-9, 0, 0, 0, 0, 0,
                                              0, 1e-3, 1e-9, 0, 0, 0,
                                              0, 0, 1e6, 0, 0, 0,
                                              0, 0, 0, 1e6, 0, 0,
                                              0, 0, 0, 0, 1e6, 0,
                                              0, 0, 0, 0, 0, 1e-9};
    msgOdom.twist.covariance = covarianceTwist;

    // 里程计坐标系TF
    tfOdom.header.frame_id = "odom";
    tfOdom.child_frame_id = "base_link";
    // tfOdom.header.stamp = msgOdom.header.stamp;
    tfOdom.transform.translation.x = msgOdom.pose.pose.position.x;
    tfOdom.transform.translation.y = msgOdom.pose.pose.position.y;
    tfOdom.transform.translation.z = msgOdom.pose.pose.position.z;
    tfOdom.transform.rotation.w = msgOdom.pose.pose.orientation.w;
    tfOdom.transform.rotation.x = msgOdom.pose.pose.orientation.x;
    tfOdom.transform.rotation.y = msgOdom.pose.pose.orientation.y;
    tfOdom.transform.rotation.z = msgOdom.pose.pose.orientation.z;
}