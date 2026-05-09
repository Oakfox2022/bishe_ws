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
 * @file estimator.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief 状态估计器
 * @version 0.1
 * @date 2025-04-08
 *
 * @copyright Copyright (c) 2025
 *
 */

#include <memory>
#include <vector>
#include "robot/quadrobot.hpp"
#include "ctrl/filter.hpp"
#include "gait/waving.hpp"
#include "utils/state.hpp"
#include "string"
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

class Estimator
{
public:
    Estimator(QuadRobot *robotModel, RobotState *states, VecInt4 *contact, Vec4 *phase, double dt);
    ~Estimator();
    Vec3 getPosition();
    Vec3 getVelocity();
    Vec3 getFootPos(int i);
    Vec34 getFeetPos();
    Vec34 getFeetVel();
    Vec34 getPosFeet2BGlobal();
    void run();

    // Odometry
    nav_msgs::msg::Odometry msgOdom;
    geometry_msgs::msg::TransformStamped tfOdom;

private:
    void upOdometry();

    // Linear System
    Eigen::Matrix<double, 18, 1> _xhat; // The state of estimator, position(3)+velocity(3)+feet position(3x4)
    Vec3 _u;                            // The input of estimator
    Eigen::Matrix<double, 28, 1> _y;    // The measurement value of output y
    Eigen::Matrix<double, 28, 1> _yhat; // The prediction of output y
    Eigen::Matrix<double, 18, 18> _A;   // The transtion matrix of estimator
    Eigen::Matrix<double, 18, 3> _B;    // The input matrix
    Eigen::Matrix<double, 28, 18> _C;   // The output matrix
    // Covariance Matrix
    Eigen::Matrix<double, 18, 18> _P;       // Prediction covariance
    Eigen::Matrix<double, 18, 18> _Ppriori; // Priori prediction covariance
    Eigen::Matrix<double, 18, 18> _Q;       // Dynamic simulation covariance
    Eigen::Matrix<double, 28, 28> _R;       // Measurement covariance
    Eigen::Matrix<double, 18, 18> _QInit;   // Initial value of Dynamic simulation covariance
    Eigen::Matrix<double, 28, 28> _RInit;   // Initial value of Measurement covariance
    Vec18 qDig;                             // adjustable process noise covariance
    Mat3 _Cu;                               // The covariance of system input u
    // Output Measurement
    Eigen::Matrix<double, 12, 1> _feetPos2Body;              // The feet positions to body, in the global coordinate
    Eigen::Matrix<double, 12, 1> _feetVel2Body;              // The feet velocity to body, in the global coordinate
    Eigen::Matrix<double, 4, 1> _feetH;                      // The Height of each foot, in the global coordinate
    Eigen::Matrix<double, 28, 28> _S;                        // _S = C*P*C.T + R
    Eigen::PartialPivLU<Eigen::Matrix<double, 28, 28>> _Slu; // _S.lu()
    Eigen::Matrix<double, 28, 1> _Sy;                        // _Sy = _S.inv() * (y - yhat)
    Eigen::Matrix<double, 28, 18> _Sc;                       // _Sc = _S.inv() * C
    Eigen::Matrix<double, 28, 28> _SR;                       // _SR = _S.inv() * R
    Eigen::Matrix<double, 28, 18> _STC;                      // _STC = (_S.transpose()).inv() * C
    Eigen::Matrix<double, 18, 18> _IKC;                      // _IKC = I - KC

    RotMat _rotMatB2G; // Rotate Matrix: from body to global
    Vec3 _g;
    Vec34 _feetPosGlobalKine, _feetVelGlobalKine;

    QuadRobot *robotModel;
    RobotState *robotState;
    VecInt4 *contacts;
    Vec4 *phases;
    double dealtaTime;

    double _trust;
    double _largeVariance;

    // Low pass filters
    std::vector<std::shared_ptr<LowPassing>> lowPassFilter;

    // Tuning
    std::string _estName;
};
