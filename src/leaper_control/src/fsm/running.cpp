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
 * @file running.cpp
 * @author Leo (liaotengjun@saishukeji.com)
 * @brief 基于强化学习（RL）的智能体运动控制
 * @version 0.1
 * @date 2025-05-23
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "fsm/running.hpp"

FsmRunning::FsmRunning(Motions *mot)
    : FSMState(mot, FsmMode::RUNNING)
{
    // 加载RL模型配置
    this->ReadYaml(std::string(CMAKE_CURRENT_SOURCE_DIR) + "/config/model_isaacgym/config.yaml");
    torch::autograd::GradMode::set_enabled(false);
    if (this->params.observations_history.size() != 0)
        this->history_obs_buf = ObserBuff(1, this->params.num_observations, this->params.observations_history.size());

    this->InitObservations();
    this->InitOutputs();
    this->InitControl();
    running_state = STATE_RL_RUNNING;

    // model
    std::string model_path = std::string(CMAKE_CURRENT_SOURCE_DIR) + "/config/model_isaacgym/" + this->params.model_name;
    this->model = torch::jit::load(model_path);
}

FsmRunning::~FsmRunning()
{
}

void FsmRunning::enter()
{
    robotState->joys.mode = FsmMode::NOTHING; // 重置遥控指令
    motions->setAllSwing();
}

void FsmRunning::exit()
{
    motions->automove = false; // 遥控模式（退出自动模式）
}

FsmMode FsmRunning::checkChange()
{
    if (robotState->joys.mode == FsmMode::PASSIVE)
        return FsmMode::PASSIVE;
    else if (robotState->joys.mode == FsmMode::DOWNFIXED)
        return FsmMode::STANDFIXED;
    else
        return FsmMode::RUNNING;
}

void FsmRunning::run()
{
    frequency++;
    if (frequency >= 10) // 500Hz / 10 = 50Hz = 0.02s
    {
        frequency = 0;
        RobotControl();
        RunModel();
    }
}

void FsmRunning::RunModel()
{
    if (this->running_state == STATE_RL_RUNNING)
    {
        joys = robotState->joys;
        this->control.x = joys.ly;
        this->control.y = -joys.lx;
        this->control.yaw = -joys.rx;

        this->obs.ang_vel = torch::tensor(this->robot_state.imu.gyroscope).unsqueeze(0);
        this->obs.commands = torch::tensor({{this->control.x, this->control.y, this->control.yaw}});
        this->obs.base_quat = torch::tensor(this->robot_state.imu.quaternion).unsqueeze(0);
        this->obs.dof_pos = torch::tensor(this->robot_state.motor_state.position).narrow(0, 0, this->params.num_of_dofs).unsqueeze(0);
        this->obs.dof_vel = torch::tensor(this->robot_state.motor_state.velocity).narrow(0, 0, this->params.num_of_dofs).unsqueeze(0);

        torch::Tensor clamped_actions = this->Forward();

        for (int i : this->params.hip_scale_reduction_indices)
        {
            clamped_actions[0][i] *= this->params.hip_scale_reduction;
        }

        this->obs.actions = clamped_actions;
        torch::Tensor origin_output_torques = this->ComputeTorques(this->obs.actions);
        this->output_torques = torch::clamp(origin_output_torques, -(this->params.torque_limits), this->params.torque_limits);
        this->output_dof_pos = this->ComputePosition(this->obs.actions);
    }
}

torch::Tensor FsmRunning::Forward()
{
    torch::autograd::GradMode::set_enabled(false);
    torch::Tensor clamped_obs = this->ComputeObservation();
    torch::Tensor actions;
    if (this->params.observations_history.size() != 0)
    {
        this->history_obs_buf.insert(clamped_obs);
        this->history_obs = this->history_obs_buf.get_obs_vec(this->params.observations_history);
        actions = this->model.forward({this->history_obs}).toTensor();
    }
    else
        actions = this->model.forward({clamped_obs}).toTensor();

    if (this->params.clip_actions_upper.numel() != 0 && this->params.clip_actions_lower.numel() != 0)
        return torch::clamp(actions, this->params.clip_actions_lower, this->params.clip_actions_upper);
    else
        return actions;
}

void FsmRunning::RobotControl()
{
    this->GetState(&this->robot_state);
    this->StateController(&this->robot_state, &this->robot_command);
    this->SetCommand(&this->robot_command);
}

// FL_hip_joint FL_thigh_joint FL_calf_joint
// FR_hip_joint FR_thigh_joint FR_calf_joint
// RL_hip_joint RL_thigh_joint RL_calf_joint
// RR_hip_joint RR_thigh_joint RR_calf_joint
void FsmRunning::GetState(RobotStates<double> *state)
{
    if (this->params.framework == "isaacgym")
    {
        state->imu.quaternion[3] = motions->states->imu.quaternion[0]; // W
        state->imu.quaternion[0] = motions->states->imu.quaternion[1]; // X
        state->imu.quaternion[1] = motions->states->imu.quaternion[2]; // Y
        state->imu.quaternion[2] = motions->states->imu.quaternion[3]; // Z
    }
    else if (this->params.framework == "isaacsim")
    {
        state->imu.quaternion[0] = motions->states->imu.quaternion[0]; // W
        state->imu.quaternion[1] = motions->states->imu.quaternion[1]; // X
        state->imu.quaternion[2] = motions->states->imu.quaternion[2]; // Y
        state->imu.quaternion[3] = motions->states->imu.quaternion[3]; // Z
    }

    state->imu.gyroscope[0] = motions->states->imu.gyroscope[0]; // X
    state->imu.gyroscope[1] = motions->states->imu.gyroscope[1]; // Y
    state->imu.gyroscope[2] = motions->states->imu.gyroscope[2]; // Z

    state->imu.accelerometer[0] = motions->states->imu.accelerometer[0]; // X
    state->imu.accelerometer[1] = motions->states->imu.accelerometer[1]; // Y
    state->imu.accelerometer[2] = motions->states->imu.accelerometer[2]; // Z

    for (int i = 0; i < 3; i++)
    {
        // FL
        state->motor_state.position[i] = motions->states->joints[i + 3].position;
        state->motor_state.velocity[i] = motions->states->joints[i + 3].velocity;
        state->motor_state.torque[i] = motions->states->joints[i + 3].torque;
        // FR
        state->motor_state.position[i + 3] = motions->states->joints[i].position;
        state->motor_state.velocity[i + 3] = motions->states->joints[i].velocity;
        state->motor_state.torque[i + 3] = motions->states->joints[i].torque;
        // BL
        state->motor_state.position[i + 6] = motions->states->joints[i + 9].position;
        state->motor_state.velocity[i + 6] = motions->states->joints[i + 9].velocity;
        state->motor_state.torque[i + 6] = motions->states->joints[i + 9].torque;
        // BR
        state->motor_state.position[i + 9] = motions->states->joints[i + 6].position;
        state->motor_state.velocity[i + 9] = motions->states->joints[i + 6].velocity;
        state->motor_state.torque[i + 9] = motions->states->joints[i + 6].torque;
    }
}

void FsmRunning::SetCommand(const RobotCommand<double> *command)
{
    for (int i = 0; i < 3; i++)
    {
        // FR
        robotCtrl->joints[i].kp = command->motor_command.kp[i + 3];             // kp
        robotCtrl->joints[i].kd = command->motor_command.kd[i + 3];             // kd
        robotCtrl->joints[i].position = command->motor_command.position[i + 3]; // 位置
        robotCtrl->joints[i].velocity = command->motor_command.velocity[i + 3]; // 速度
        robotCtrl->joints[i].torque = command->motor_command.torque[i + 3];     // 力矩
        // FL
        robotCtrl->joints[i + 3].kp = command->motor_command.kp[i];             // kp
        robotCtrl->joints[i + 3].kd = command->motor_command.kd[i];             // kd
        robotCtrl->joints[i + 3].position = command->motor_command.position[i]; // 位置
        robotCtrl->joints[i + 3].velocity = command->motor_command.velocity[i]; // 速度
        robotCtrl->joints[i + 3].torque = command->motor_command.torque[i];     // 力矩
        // BR
        robotCtrl->joints[i + 6].kp = command->motor_command.kp[i + 9];             // kp
        robotCtrl->joints[i + 6].kd = command->motor_command.kd[i + 9];             // kd
        robotCtrl->joints[i + 6].position = command->motor_command.position[i + 9]; // 位置
        robotCtrl->joints[i + 6].velocity = command->motor_command.velocity[i + 9]; // 速度
        robotCtrl->joints[i + 6].torque = command->motor_command.torque[i + 9];     // 力矩
        // BL
        robotCtrl->joints[i + 9].kp = command->motor_command.kp[i + 6];             // kp
        robotCtrl->joints[i + 9].kd = command->motor_command.kd[i + 6];             // kd
        robotCtrl->joints[i + 9].position = command->motor_command.position[i + 6]; // 位置
        robotCtrl->joints[i + 9].velocity = command->motor_command.velocity[i + 6]; // 速度
        robotCtrl->joints[i + 9].torque = command->motor_command.torque[i + 6];     // 力矩
    }
}