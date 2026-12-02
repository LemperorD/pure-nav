#pragma once

#include <Eigen/Core>

namespace pure::autoaim::gimbal {

  /// @brief 由云台原点到目标的向量解算跟随角度。
  /// @param[in] delta 目标相对云台原点的位置，m。
  /// @param[out] yaw_rad 绕 +z 的偏航角，rad。
  /// @param[out] pitch_rad 绕 +y 的俯仰角，向上为正，rad。
  /// @return 水平距离为零或角度非有限时返回 false。
  bool solve(const Eigen::Vector3d& delta, double& yaw_rad, double& pitch_rad);

}  // namespace pure::autoaim::gimbal
