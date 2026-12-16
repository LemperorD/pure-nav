#include "ballistics.hpp"

#include <algorithm>
#include <cmath>

#include "gimbal_solver.hpp"

namespace pure::autoaim::gimbal {
  namespace {
    bool positionAt(const std::vector<BallisticSample>& samples, double time_s,
                    Eigen::Vector3d& position) {
      if (samples.empty() || !std::isfinite(time_s)
          || time_s < samples.front().time_s
          || time_s > samples.back().time_s) {
        return false;
      }
      auto upper = std::lower_bound(
          samples.begin(), samples.end(), time_s,
          [](const BallisticSample& sample, double stamp) {
            return sample.time_s < stamp;
          });
      if (upper == samples.begin()) {
        position = upper->position;
        return true;
      }
      if (upper == samples.end()) {
        position = samples.back().position;
        return true;
      }
      const auto& high = *upper;
      const auto& low = *(upper - 1);
      if (!(high.time_s > low.time_s)) {
        position = low.position;
        return true;
      }
      const double fraction = (time_s - low.time_s)
                            / (high.time_s - low.time_s);
      position = low.position + fraction * (high.position - low.position);
      return position.allFinite();
    }

    // F(T)=||p_target(t_launch+T)-0.5 g T²||²-(v0 T)²。初速固定时，低弧解是
    // 从正到负的首个零点；继续扫描会到达高弧解或完全越过目标。
    bool residual(const std::vector<BallisticSample>& samples,
                  const Eigen::Vector3d& gravity,
                  const BallisticOptions& options, double flight_s,
                  double& value, Eigen::Vector3d& target) {
      if (!positionAt(samples, options.launch_latency_s + flight_s, target)) {
        return false;
      }
      const Eigen::Vector3d displacement = target
                                         - 0.5 * gravity * flight_s * flight_s;
      value = displacement.squaredNorm()
            - options.initial_speed_mps * options.initial_speed_mps * flight_s
                  * flight_s;
      return std::isfinite(value);
    }
  }  // namespace

  BallisticSolution solve(const std::vector<BallisticSample>& samples,
                          const Eigen::Vector3d& gravity,
                          const BallisticOptions& options) {
    BallisticSolution result;
    if (samples.empty() || !gravity.allFinite()
        || !std::isfinite(options.initial_speed_mps)
        || options.initial_speed_mps <= 0
        || !std::isfinite(options.launch_latency_s)
        || options.launch_latency_s < 0
        || !std::isfinite(options.max_flight_time_s)
        || options.max_flight_time_s <= 0
        || !std::isfinite(options.search_step_s)
        || options.search_step_s <= 0) {
      return result;
    }
    for (std::size_t i = 0; i < samples.size(); ++i) {
      if (!std::isfinite(samples[i].time_s) || !samples[i].position.allFinite()
          || (i && samples[i].time_s <= samples[i - 1].time_s)) {
        return result;
      }
    }
    if (options.launch_latency_s > samples.back().time_s) {
      return result;
    }
    const double max_flight = std::min(
        options.max_flight_time_s,
        samples.back().time_s - options.launch_latency_s);
    if (!(max_flight > 0)) {
      return result;
    }
    double start_value = 0.;
    Eigen::Vector3d start_target;
    if (!residual(samples, gravity, options, 0., start_value, start_target)
        || start_value <= 1e-12) {
      return result;
    }
    double lower = 0., upper = 0.;
    bool bracketed = false;
    const double step = std::min(options.search_step_s, max_flight);
    double previous_time = 0.;
    for (double flight = step;; flight += step) {
      const double clamped = std::min(flight, max_flight);
      double value = 0.;
      Eigen::Vector3d target;
      if (!residual(samples, gravity, options, clamped, value, target)) {
        return result;
      }
      if (value <= 0.) {
        lower = previous_time;
        upper = clamped;
        bracketed = true;
        break;
      }
      previous_time = clamped;
      if (clamped >= max_flight) {
        break;
      }
    }
    if (!bracketed) {
      return result;
    }
    double low_value = 0.;
    Eigen::Vector3d low_target;
    if (!residual(samples, gravity, options, lower, low_value, low_target)) {
      return result;
    }
    for (int iteration = 0; iteration < 48; ++iteration) {
      const double middle = 0.5 * (lower + upper);
      double value = 0.;
      Eigen::Vector3d target;
      if (!residual(samples, gravity, options, middle, value, target)) {
        return result;
      }
      if (value > 0.) {
        lower = middle;
      } else {
        upper = middle;
      }
    }
    const double flight = 0.5 * (lower + upper);
    Eigen::Vector3d target;
    double value = 0.;
    if (!residual(samples, gravity, options, flight, value, target)
        || std::abs(value) > 1e-8) {
      return result;
    }
    const Eigen::Vector3d velocity = (target - 0.5 * gravity * flight * flight)
                                   / flight;
    if (!velocity.allFinite()) {
      return result;
    }
    const Eigen::Vector3d direction = velocity.normalized();
    if (!direction.allFinite() || std::abs(direction.norm() - 1.) > 1e-9) {
      return result;
    }
    if (!gimbal::solve(direction, result.yaw_rad, result.pitch_rad)) {
      return result;
    }
    result.valid = std::isfinite(flight) && flight > 0;
    result.flight_time_s = flight;
    result.aim_position = target;
    return result;
  }
}  // namespace pure::autoaim::gimbal
