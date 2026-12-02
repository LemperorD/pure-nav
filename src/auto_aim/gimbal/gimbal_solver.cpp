#include "gimbal_solver.hpp"

#include <cmath>

namespace pure::autoaim::gimbal {

  bool solve(const Eigen::Vector3d& delta, double& yaw_rad, double& pitch_rad) {
    const double horizontal = std::sqrt(delta.x() * delta.x()
                                        + delta.y() * delta.y());
    if (horizontal < 1e-9) {
      return false;
    }
    yaw_rad = std::atan2(delta.y(), delta.x());
    pitch_rad = std::atan2(delta.z(), horizontal);
    return std::isfinite(yaw_rad) && std::isfinite(pitch_rad);
  }

}  // namespace pure::autoaim::gimbal
