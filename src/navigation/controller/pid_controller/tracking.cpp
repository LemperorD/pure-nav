#include "tracking.hpp"

#include <algorithm>
#include <cmath>

namespace pure::controller::pid {
  Tracking::Tracking(Gains translation, Gains rotation, double period_s)
      : translation_(period_s, 1e6, 0, translation.proportional,
                     translation.derivative, translation.integral),
        rotation_(period_s, 1e6, -1e6, rotation.proportional,
                  rotation.derivative, rotation.integral) {
  }

  void Tracking::reset() {
    translation_.reset();
    rotation_.reset();
  }

  void Tracking::resetHeading() {
    rotation_.reset();
  }

  Eigen::Vector2d Tracking::linear(const Eigen::Vector2d& delta,
                                   double goal_distance, double max_speed,
                                   double dt_s) {
    const double distance = delta.norm();
    if (distance <= 1e-9) {
      return Eigen::Vector2d::Zero();
    }
    const double speed = std::min(
        max_speed,
        translation_.calculate(std::min(goal_distance, distance), 0, dt_s));
    return delta.normalized() * speed;
  }

  double Tracking::yawRate(double desired_yaw, double measured_yaw,
                           double dt_s) {
    const double error = std::remainder(desired_yaw - measured_yaw,
                                        2 * std::acos(-1.));
    return rotation_.calculate(error, 0, dt_s);
  }
}  // namespace pure::controller::pid
