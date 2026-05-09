

## 四足机器人Gazebo仿真插件
### Quad_Plugin
* 数据（APP → Gazebo）
  * 关节位置: position  motions.joint_position_command_interface_[i].get().set_value(0)
  * 关节速度: velocity  motions.joint_velocity_command_interface_[i].get().set_value(0)
  * 关节力矩: torque    motions.joint_torque_command_interface_[i].get().set_value(0);
  * 关节力Kp: kp        motions.joint_kp_command_interface_[i].get().set_value(kp_);
  * 关节力Kd: kd        motions.joint_kd_command_interface_[i].get().set_value(kd_);

* 数据（Gazebo → APP）
  * 关节位置: position  ctrl_component_.joint_position_state_interface_[i * 3].get().get_value()
  * 关节速度: velocity  ctrl_component_.joint_velocity_state_interface_[i * 3].get().get_value()
  * 关节力矩: torque    
  * IMU数据: imu        ctrl_component_.imu_state_interface_[0].get().get_value()


## joints:
## - Joint_FL_Hip     lower="-0.576" upper="0.576"
## - Joint_FL_Thigh   lower="-0.785" upper="3.4907"
## - Joint_FL_Calf    lower="-2.5113" upper="-0.8958"
## - Joint_FR_Hip     lower="-0.576" upper="0.576"
## - Joint_FR_Thigh   lower="-0.785" upper="3.4907"
## - Joint_FR_Calf    lower="-2.5113" upper="-0.8958"
## - Joint_BL_Hip     lower="-0.576" upper="0.576"
## - Joint_BL_Thigh   lower="-0.785" upper="3.4907"
## - Joint_BL_Calf    lower="-2.5113" upper="-0.8958"
## - Joint_BR_Hip     lower="-0.576" upper="0.576"
## - Joint_BR_Thigh   lower="-0.785" upper="3.4907"
## - Joint_BR_Calf    lower="-2.5113" upper="-0.8958"
