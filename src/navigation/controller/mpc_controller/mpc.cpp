#include "mpc.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace pure::controller::mpc {
  Solver::Solver(Options options) : options_(options) {
    const auto& c = options_;
    if (c.horizon < 2 || c.horizon > 100 || c.iterations < 1
        || c.iterations > 2000 || !std::isfinite(c.step_s) || c.step_s < .005
        || c.step_s > .5) {
      throw std::invalid_argument("invalid MPC horizon, iterations or step");
    }
    for (const auto v : {c.position_weight, c.heading_weight, c.velocity_weight,
                         c.slew_weight, c.terminal_weight, c.tolerance}) {
      if (!std::isfinite(v) || v <= 0 || v > 1e6) {
        throw std::invalid_argument(
            "MPC weights and tolerance must be positive");
      }
    }
    reset();
  }

  void Solver::reset() {
    inputs_.assign(options_.horizon, core::Vec3d::Zero());
    previous_.setZero();
  }

  void Solver::resetHeading() {
    for (auto& input : inputs_) {
      input.z() = 0;
    }
    previous_.z() = 0;
  }

  Solution Solver::solve(const core::Vec3d& initial,
                         const std::vector<Reference>& reference,
                         double max_speed, double max_yaw_rate,
                         std::optional<double> fixed_yaw_rate) {
    Solution result;
    if (!initial.allFinite() || reference.size() != inputs_.size()
        || !std::isfinite(max_speed) || max_speed <= 0
        || !std::isfinite(max_yaw_rate) || max_yaw_rate <= 0
        || (fixed_yaw_rate
            && (!std::isfinite(*fixed_yaw_rate)
                || std::abs(*fixed_yaw_rate) > max_yaw_rate))) {
      reset();
      return result;
    }
    for (const auto& r : reference) {
      if (!r.pose.allFinite() || !r.velocity.allFinite()) {
        reset();
        return result;
      }
    }
    const auto& c = options_;
    const core::Vec3d q(c.position_weight, c.position_weight, c.heading_weight);
    // The condensed integration matrix has norm <= N*dt. This conservative
    // Hessian bound keeps fixed-step projected gradient stable for every
    // weight.
    const double lipschitz = 2
                           * (q.maxCoeff() * std::max(1., c.terminal_weight)
                                  * std::pow(c.horizon * c.step_s, 2)
                              + c.velocity_weight + 4 * c.slew_weight);
    const double alpha = 1 / lipschitz;
    auto project = [&](core::Vec3d u) {
      const double speed = u.head<2>().norm();
      if (speed > max_speed) {
        u.head<2>() *= max_speed / speed;
      }
      u.z() = fixed_yaw_rate.value_or(
          std::clamp(u.z(), -max_yaw_rate, max_yaw_rate));
      return u;
    };
    // Shift the old plan, then reproject because capability limits may change.
    for (std::size_t k = 0; k < inputs_.size(); ++k) {
      inputs_[k] = project(inputs_[std::min(k + 1, inputs_.size() - 1)]);
    }
    std::vector<core::Vec3d> states(inputs_.size()), gradient(inputs_.size());
    for (int iteration = 0; iteration < c.iterations; ++iteration) {
      core::Vec3d x = initial;
      for (std::size_t k = 0; k < inputs_.size(); ++k) {
        x += c.step_s * inputs_[k];
        states[k] = x;
      }
      core::Vec3d adjoint = core::Vec3d::Zero();
      for (int k = c.horizon - 1; k >= 0; --k) {
        const double terminal = k == c.horizon - 1 ? c.terminal_weight : 1.;
        adjoint += 2 * terminal * q.cwiseProduct(states[k] - reference[k].pose);
        const core::Vec3d before = k == 0 ? previous_ : inputs_[k - 1];
        gradient[k] = c.step_s * adjoint
                    + 2 * c.velocity_weight
                          * (inputs_[k] - reference[k].velocity)
                    + 2 * c.slew_weight * (inputs_[k] - before);
        if (k + 1 < c.horizon) {
          gradient[k] += 2 * c.slew_weight * (inputs_[k] - inputs_[k + 1]);
        }
      }
      result.residual = 0;
      for (std::size_t k = 0; k < inputs_.size(); ++k) {
        const auto next = project(inputs_[k] - alpha * gradient[k]);
        result.residual = std::max(result.residual,
                                   (next - inputs_[k]).cwiseAbs().maxCoeff());
        inputs_[k] = next;
      }
      if (!std::isfinite(result.residual)) {
        reset();
        return {};
      }
      if (result.residual <= c.tolerance) {
        break;
      }
    }
    core::Vec3d x = initial;
    for (const auto& u : inputs_) {
      x += c.step_s * u;
      if (!x.allFinite()) {
        reset();
        return {};
      }
      result.predicted.push_back(x);
    }
    result.velocity = inputs_.front();
    previous_ = result.velocity;
    result.valid = true;
    return result;
  }
}  // namespace pure::controller::mpc
