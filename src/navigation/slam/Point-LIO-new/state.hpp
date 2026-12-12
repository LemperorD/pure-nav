#pragma once

#include <Eigen/Geometry>
#include <cmath>

#include "data/type_alias.hpp"

namespace pure::slam::pointlio_new {
  /// @brief 叉乘矩阵，满足 skew(a) * b = a × b。
  inline Eigen::Matrix3d skew(const core::Vec3d& a) {
    Eigen::Matrix3d matrix;
    matrix << 0, -a.z(), a.y(), a.z(), 0, -a.x(), -a.y(), a.x(), 0;
    return matrix;
  }

  /// @brief 将机体系旋转向量（rad）映射到 SO(3)。
  inline core::Quaterniond expSO3(const core::Vec3d& angle) {
    const double norm = angle.norm();
    if (norm == 0) {
      return core::Quaterniond::Identity();
    }
    return core::Quaterniond(Eigen::AngleAxisd(norm, angle / norm));
  }

  /// @brief SO(3) 右雅可比，将角速度误差映射到传播后的切空间。
  inline Eigen::Matrix3d rightJacobian(const core::Vec3d& angle) {
    const double theta = angle.norm();
    const auto cross = skew(angle);
    // 小角度下直接计算 1 - cos(theta) 会损失有效位。
    if (theta < 1e-4) {
      return Eigen::Matrix3d::Identity() - 0.5 * cross + cross * cross / 6.;
    }
    const double squared = theta * theta;
    return Eigen::Matrix3d::Identity()
         - ((1. - std::cos(theta)) / squared) * cross
         + ((theta - std::sin(theta)) / (squared * theta)) * cross * cross;
  }

  /// @brief 两种模型共用的名义状态及其三维误差块起始列。
  struct InertialState {
    static constexpr int kPosition = 0;
    static constexpr int kRotation = 3;
    static constexpr int kExtrinsicRotation = 6;
    static constexpr int kExtrinsicTranslation = 9;
    static constexpr int kVelocity = 12;
    static constexpr int kGravity = 21;

    core::Pose3D pose;           ///< IMU 在世界系的位姿。
    core::Pose3D lidar_in_base;  ///< 沿用上游外参块，点云由公共层变换。
    core::Vec3d velocity = core::Vec3d::Zero();    ///< 世界系，m/s。
    core::Vec3d gravity = core::Vec3d::Zero();     ///< 世界系，m/s²。
    core::Vec3d gyro_bias = core::Vec3d::Zero();   ///< 机体系，rad/s。
    core::Vec3d accel_bias = core::Vec3d::Zero();  ///< 机体系，m/s²。
  };

  /// @brief 24 维输入模型，IMU 读数减去偏置后直接驱动传播。
  struct InputState : InertialState {
    static constexpr int kGyroBias = 15;
    static constexpr int kAccelBias = 18;
    static constexpr int kSize = 24;
  };

  /// @brief 30 维输出模型，IMU 观测量等于运动状态与对应偏置之和。
  struct OutputState : InertialState {
    static constexpr int kAngularVelocity = 15;
    static constexpr int kSpecificForce = 18;
    static constexpr int kGyroBias = 24;
    static constexpr int kAccelBias = 27;
    static constexpr int kSize = 30;

    core::Vec3d angular_velocity = core::Vec3d::Zero();  ///< 机体系，rad/s。
    core::Vec3d specific_force = core::Vec3d::Zero();    ///< 机体系，m/s²。
  };
}  // namespace pure::slam::pointlio_new
