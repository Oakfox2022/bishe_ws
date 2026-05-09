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
 * @file rl.hpp
 * @author Leo (liaotengjun@saishukeji.com)
 * @brief 基于强化学习（RL）的智能体运动控制
 * @version 0.1
 * @date 2025-05-23
 *
 * @copyright Copyright (c) 2025
 *
 */
#ifdef PROFILING
#undef PROFILING
#endif

#include <torch/script.h>
#include <iostream>
#include <string>
#include <unistd.h>
#include <mutex>
#include <yaml-cpp/yaml.h>

namespace LOGGER
{
    const std::string INFO = "\033[0;37m[INFO]\033[0m ";
    const std::string WARNING = "\033[0;33m[WARNING]\033[0m ";
    const std::string ERROR = "\033[0;31m[ERROR]\033[0m ";
    const std::string DEBUG = "\033[0;32m[DEBUG]\033[0m ";
}

template <typename T>
struct RobotCommand
{
    struct MotorCommand
    {
        std::vector<T> position = std::vector<T>(32, 0.0);
        std::vector<T> velocity = std::vector<T>(32, 0.0);
        std::vector<T> torque = std::vector<T>(32, 0.0);
        std::vector<T> kp = std::vector<T>(32, 0.0);
        std::vector<T> kd = std::vector<T>(32, 0.0);
    } motor_command;
};

template <typename T>
struct RobotStates
{
    struct IMU
    {
        std::vector<T> quaternion = {1.0, 0.0, 0.0, 0.0}; // w, x, y, z
        std::vector<T> gyroscope = {0.0, 0.0, 0.0};       // X,Y,Z
        std::vector<T> accelerometer = {0.0, 0.0, 0.0};   // X,Y,Z
    } imu;

    struct MotorState
    {
        std::vector<T> position = std::vector<T>(32, 0.0);
        std::vector<T> velocity = std::vector<T>(32, 0.0);
        std::vector<T> torque = std::vector<T>(32, 0.0);
    } motor_state;
};

enum STATE
{
    STATE_WAITING = 0,
    STATE_POS_GETUP,
    STATE_RL_INIT,
    STATE_RL_RUNNING,
    STATE_POS_GETDOWN,
    STATE_RESET_SIMULATION,
    STATE_TOGGLE_SIMULATION,
};

struct Control
{
    STATE control_state;
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
};

struct ModelParams
{
    std::string model_name;
    std::string framework;
    double dt;
    int decimation;
    int num_observations;
    std::vector<std::string> observations;
    std::vector<int> observations_history;
    double damping;
    double stiffness;
    double action_scale;
    double hip_scale_reduction;
    std::vector<int> hip_scale_reduction_indices;
    int num_of_dofs;
    double lin_vel_scale;
    double ang_vel_scale;
    double dof_pos_scale;
    double dof_vel_scale;
    double clip_obs;
    torch::Tensor clip_actions_upper;
    torch::Tensor clip_actions_lower;
    torch::Tensor torque_limits;
    torch::Tensor rl_kd;
    torch::Tensor rl_kp;
    torch::Tensor fixed_kp;
    torch::Tensor fixed_kd;
    torch::Tensor commands_scale;
    torch::Tensor default_dof_pos;
    std::vector<std::string> joint_controller_names;
};

struct Observations
{
    torch::Tensor lin_vel;
    torch::Tensor ang_vel;
    torch::Tensor gravity_vec;
    torch::Tensor commands;
    torch::Tensor base_quat;
    torch::Tensor dof_pos;
    torch::Tensor dof_vel;
    torch::Tensor actions;
};

class RL
{
public:
    RL() {};
    ~RL() {};

    ModelParams params;
    Observations obs;

    RobotStates<double> robot_state;
    RobotCommand<double> robot_command;
    std::mutex robot_state_mutex;

    // init
    void InitObservations();
    void InitOutputs();
    void InitControl();

    // rl functions
    virtual torch::Tensor Forward() = 0;
    torch::Tensor ComputeObservation();
    virtual void GetState(RobotStates<double> *state) = 0;
    virtual void SetCommand(const RobotCommand<double> *command) = 0;
    void StateController(const RobotStates<double> *state, RobotCommand<double> *command);
    torch::Tensor ComputeTorques(torch::Tensor actions);
    torch::Tensor ComputePosition(torch::Tensor actions);
    torch::Tensor QuatRotateInverse(torch::Tensor q, torch::Tensor v, const std::string &framework);

    // yaml params
    void ReadYaml(std::string path);

    // control
    Control control;

    // others
    std::string robot_name;
    STATE running_state = STATE_RL_RUNNING; // default running_state set to STATE_RL_RUNNING

    // protect func
    void TorqueProtect(torch::Tensor origin_output_torques);
    void AttitudeProtect(const std::vector<double> &quaternion, float pitch_threshold, float roll_threshold);

protected:
    // rl module
    torch::jit::script::Module model;
    // output buffer
    torch::Tensor output_torques;
    torch::Tensor output_dof_pos;
};
