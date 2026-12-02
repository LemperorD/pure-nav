#include "mpc_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace pure::autoaim::gimbal {
  MpcController::MpcController(MpcOptions options) : options_(options) {
    const auto positive = [](double x) { return std::isfinite(x) && x > 0; };
    if (options.horizon < 2 || options.horizon > 80 || options.iterations < 1
        || options.iterations > 2000 || !positive(options.step_s)
        || !positive(options.response_time_s) || !positive(options.angle_weight)
        || !positive(options.rate_weight) || !positive(options.effort_weight)
        || !std::isfinite(options.slew_weight) || options.slew_weight < 0
        || !positive(options.terminal_weight) || !positive(options.tolerance)) {
      throw std::invalid_argument("invalid gimbal MPC options");
    }
    const int n = options.horizon;
    const double decay = std::exp(-options.step_s / options.response_time_s);
    const double lag = options.response_time_s * (1 - decay);
    // 零阶保持精确离散化：q'=v，v'=(u-v)/tau；u 是设备速度环指令。
    transition_ << 1, lag, 0, decay;
    const Eigen::Vector2d input(options.step_s - lag, 1 - decay);
    Eigen::MatrixXd sensitivity = Eigen::MatrixXd::Zero(2, n);
    Eigen::Vector2d free(0, 1);
    angles_.resize(n, n);
    rates_.resize(n, n);
    free_angles_.resize(n);
    free_rates_.resize(n);
    for (int k = 0; k < n; ++k) {
      sensitivity = (transition_ * sensitivity).eval();
      sensitivity.col(k) += input;
      free = transition_ * free;
      angles_.row(k) = sensitivity.row(0);
      rates_.row(k) = sensitivity.row(1);
      free_angles_[k] = free[0];
      free_rates_[k] = free[1];
    }
    Eigen::VectorXd weights = Eigen::VectorXd::Ones(n);
    weights[n - 1] = options.terminal_weight;
    // 采用 1/2 缩放的目标函数，H u + g 即梯度。正 effort 保证 H 正定。
    hessian_ = options.angle_weight * angles_.transpose() * weights.asDiagonal()
                 * angles_
             + options.rate_weight * rates_.transpose() * weights.asDiagonal()
                   * rates_
             + options.effort_weight * Eigen::MatrixXd::Identity(n, n);
    Eigen::MatrixXd difference = Eigen::MatrixXd::Identity(n, n);
    for (int k = 1; k < n; ++k) {
      difference(k, k - 1) = -1;
    }
    hessian_ += options.slew_weight * difference.transpose() * difference;
    if (!hessian_.allFinite()) {
      throw std::invalid_argument("gimbal MPC weights overflow");
    }
    warm_ = Eigen::VectorXd::Zero(n);
  }

  void MpcController::reset() {
    warm_.setZero();
    previous_rate_ = 0;
  }

  MpcResult MpcController::step(double measured_rate,
                                const std::vector<AxisReference>& reference,
                                double max_rate_rps) {
    MpcResult result;
    result.residual = std::numeric_limits<double>::infinity();
    const int n = options_.horizon;
    if (reference.size() != static_cast<std::size_t>(n)
        || !std::isfinite(measured_rate) || !std::isfinite(max_rate_rps)
        || max_rate_rps <= 0) {
      reset();
      return result;
    }
    Eigen::VectorXd angle_error(n), rate_error(n);
    for (int k = 0; k < n; ++k) {
      const double weight = k == n - 1 ? options_.terminal_weight : 1;
      angle_error[k] =
          weight * (free_angles_[k] * measured_rate - reference[k].angle_rad);
      rate_error[k] = weight
                    * (free_rates_[k] * measured_rate - reference[k].rate_rps);
    }
    Eigen::VectorXd gradient_constant =
        options_.angle_weight * angles_.transpose() * angle_error
        + options_.rate_weight * rates_.transpose() * rate_error;
    gradient_constant[0] -= options_.slew_weight * previous_rate_;
    if (!gradient_constant.allFinite()) {
      reset();
      return result;
    }
    Eigen::VectorXd controls =
        warm_.cwiseMax(-max_rate_rps).cwiseMin(max_rate_rps);
    Eigen::VectorXd gradient = hessian_ * controls + gradient_constant;
    for (int iteration = 0; iteration < options_.iterations; ++iteration) {
      // 每一坐标执行精确有界最小化，并增量维护梯度；盒约束不会被后处理破坏。
      for (int k = 0; k < n; ++k) {
        const double updated = std::clamp(
            controls[k] - gradient[k] / hessian_(k, k), -max_rate_rps,
            max_rate_rps);
        const double change = updated - controls[k];
        controls[k] = updated;
        gradient += change * hessian_.col(k);
      }
      // 饱和最优解的普通梯度不为零，用投影残差判断 KKT 条件。
      result.residual = 0;
      for (int k = 0; k < n; ++k) {
        const double projected = std::clamp(
            controls[k] - gradient[k] / hessian_(k, k), -max_rate_rps,
            max_rate_rps);
        result.residual = std::max(result.residual,
                                   std::abs(controls[k] - projected));
      }
      if (result.residual <= options_.tolerance) {
        break;
      }
    }
    if (!controls.allFinite() || !gradient.allFinite()
        || result.residual > options_.tolerance) {
      reset();
      return result;
    }
    result.valid = true;
    result.rate_rps = controls[0];
    previous_rate_ = controls[0];
    warm_.head(n - 1) = controls.tail(n - 1);
    warm_[n - 1] = controls[n - 1];
    return result;
  }
}  // namespace pure::autoaim::gimbal
