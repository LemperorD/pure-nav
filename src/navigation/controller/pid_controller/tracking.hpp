#pragma once

#include <Eigen/Core>

#include "pb_omni_pid_pursuit_controller/core/pid.hpp"

namespace pure::controller::pid {
  /// @brief 单通道 PID 增益。
  struct Gains {
    double proportional;
    double integral;
    double derivative;
  };

  /// @brief 全向底盘前视点的平移与航向 PID。
  class Tracking {
  public:
    /// @brief 使用两个独立通道，初始周期 s，跟踪时使用实际控制周期。
    Tracking(Gains translation, Gains rotation, double period_s);
    /// @brief 清除两个通道的误差与积分历史。
    void reset();
    /// @brief 切换航向策略时仅清除旋转通道历史。
    void resetHeading();
    /// @brief 沿世界系前视位移计算平移速度，目标距离与限速单位为 m、m/s。
    Eigen::Vector2d linear(const Eigen::Vector2d& delta, double goal_distance,
                           double max_speed, double dt_s);
    /// @brief 以最短航向误差计算角速度，角度单位 rad。
    double yawRate(double desired_yaw, double measured_yaw, double dt_s);

  private:
    pb_omni_pid_pursuit_controller::PID translation_;
    pb_omni_pid_pursuit_controller::PID rotation_;
  };
}  // namespace pure::controller::pid
