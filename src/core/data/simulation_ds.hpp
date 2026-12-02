#pragma once

#include "data/type_alias.hpp"

namespace pure::core {
  /// @brief 仿真真值，时间独立于主机时钟，不可直接作导航消息时间戳。
  struct SimulationState {
    double time_s{0};  ///< 仿真世界时间，s。
    Pose3D pose;  ///< 受控刚体在世界系中的位姿；Gazebo Sim / Ignition 为 chassis link。
    Vec3d linear_velocity{Vec3d::Zero()};   ///< 世界系速度，m/s。
    Vec3d angular_velocity{Vec3d::Zero()};  ///< 世界系角速度，rad/s。
  };

}  // namespace pure::core
