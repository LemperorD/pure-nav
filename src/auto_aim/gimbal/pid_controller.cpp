#include "pid_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace pure::autoaim::gimbal {
  PidController::PidController(PidOptions options) : options_(options) {
  }

  void PidController::reset() {
    integral_rps_ = 0;
  }

  double PidController::step(double error, double reference_rate,
                             double measured_rate, double dt_s,
                             double max_rate_rps) {
    const double base = reference_rate + options_.kp * error
                      + options_.kd * (reference_rate - measured_rate);
    const double increment = options_.ki * error * dt_s;
    if (!std::isfinite(base) || !std::isfinite(increment)
        || !std::isfinite(dt_s) || dt_s <= 0 || !std::isfinite(max_rate_rps)
        || max_rate_rps <= 0) {
      reset();
      return std::numeric_limits<double>::quiet_NaN();
    }
    const double candidate = std::clamp(integral_rps_ + increment,
                                        -options_.integral_limit_rps,
                                        options_.integral_limit_rps);
    // 输出饱和时只允许积分朝解除饱和的方向变化，防止长时间限速后反向迟滞。
    const double output = base + candidate;
    if ((output <= max_rate_rps || increment < 0)
        && (output >= -max_rate_rps || increment > 0)) {
      integral_rps_ = candidate;
    }
    return std::clamp(base + integral_rps_, -max_rate_rps, max_rate_rps);
  }
}  // namespace pure::autoaim::gimbal
