#include "predictor/rune_motion.hpp"

#include <Eigen/QR>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace pure::autoaim::predictor {
  namespace {
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kSector = 2 * kPi / 5;
    Eigen::Vector4d basis(double t, double frequency) {
      return {1, t, std::cos(frequency * t), std::sin(frequency * t)};
    }
  }  // namespace
  RuneMotion::RuneMotion(RuneMotionOptions options) : options_(options) {
    for (double value : {options.window_s, options.min_span_s,
                         options.min_frequency_rps, options.max_frequency_rps,
                         options.max_residual_rad, options.max_speed_rps}) {
      if (!std::isfinite(value) || value <= 0) {
        throw std::invalid_argument("invalid rune motion parameter");
      }
    }
    if (options.window_s > 20 || options.min_span_s >= options.window_s
        || options.min_frequency_rps >= options.max_frequency_rps
        || options.max_frequency_rps > 10 || options.max_speed_rps > 100
        || options.max_residual_rad >= kSector / 4) {
      throw std::invalid_argument("invalid rune motion window/frequency/gate");
    }
    clear();
  }
  void RuneMotion::clear() {
    samples_.clear();
    coefficients_.setZero();
    origin_ = frequency_ = offset_ = 0;
    residual_ = std::numeric_limits<double>::infinity();
    ready_ = false;
  }
  bool RuneMotion::update(double time, double value) {
    if (!std::isfinite(time) || !std::isfinite(value) || time < 0) {
      return false;
    }
    if (samples_.empty()) {
      origin_ = time;
      coefficients_[0] = value;
      samples_.push_back({time, value});
      return true;
    }
    const auto last = samples_.back();
    const double dt = time - last.time;
    if (dt <= 0 || dt * options_.max_speed_rps >= kSector / 2) {
      // 采样间隔无法排除一个扇区的混叠时，拒绝猜测旋转圈数。
      return false;
    }
    // 获取阶段的全窗口线性模型会滞后于正弦速度；解缠使用最近两次
    // 真实相位的局部速度，避免在完整拟合就绪前跳错 2pi/5 分支。
    double local_speed = 0;
    if (samples_.size() >= 2) {
      const auto previous = samples_[samples_.size() - 2];
      local_speed = std::clamp(
          (last.phase - previous.phase) / (last.time - previous.time),
          -options_.max_speed_rps, options_.max_speed_rps);
    }
    const double predicted = last.phase + local_speed * dt;
    const double continuous = predicted
                            + std::remainder(value - predicted, kSector);
    const double error = std::abs(continuous - predicted);
    if (error > std::min(kSector / 2, options_.max_speed_rps * dt
                                          + 3 * options_.max_residual_rad)) {
      return false;
    }
    offset_ = std::round((value - continuous) / kSector) * kSector;
    samples_.push_back({time, continuous});
    while (samples_.size() > 2
           && time - samples_.front().time > options_.window_s) {
      samples_.pop_front();
    }
    // 保留窗口端点，并从最密集的相邻区间移除内部样本。若只弹出最旧点，
    // 200 fps 下 240 个点仅覆盖 1.2 s，永远达不到 2 s 就绪门限。
    if (samples_.size() > 240) {
      std::size_t remove = 1;
      double shortest = std::numeric_limits<double>::infinity();
      for (std::size_t i = 1; i + 1 < samples_.size(); ++i) {
        const double span = samples_[i + 1].time - samples_[i - 1].time;
        if (span < shortest) {
          shortest = span;
          remove = i;
        }
      }
      samples_.erase(samples_.begin() + static_cast<std::ptrdiff_t>(remove));
    }
    fit();
    return true;
  }
  void RuneMotion::fit() {
    const double origin = samples_.front().time;
    const double span = samples_.back().time - origin;
    const bool periodic = options_.large && span >= options_.min_span_s
                       && samples_.size() >= 24;
    const int dimensions = periodic ? 4 : 2;
    const int count = static_cast<int>(samples_.size());
    Eigen::MatrixXd design(count, dimensions);
    Eigen::VectorXd measured(count);
    for (int i = 0; i < count; ++i) {
      measured[i] = samples_[i].phase;
    }
    double best_error = std::numeric_limits<double>::infinity();
    Eigen::Vector4d best = coefficients_;
    double best_frequency = 0;
    const int steps = periodic ? 48 : 0;
    for (int step = 0; step <= steps; ++step) {
      const double frequency = periodic ? options_.min_frequency_rps
                                              + (options_.max_frequency_rps
                                                 - options_.min_frequency_rps)
                                                    * step / steps
                                        : 0;
      for (int i = 0; i < count; ++i) {
        design.row(i) = basis(samples_[i].time - origin, frequency)
                            .head(dimensions)
                            .transpose();
      }
      Eigen::VectorXd weights = Eigen::VectorXd::Ones(count);
      Eigen::VectorXd solution = Eigen::VectorXd::Zero(dimensions);
      bool full_rank = true;
      // Huber IRLS 对通过输入门控的剩余角点抖动降权。
      for (int iteration = 0; iteration < 3; ++iteration) {
        const auto weighted = (weights.asDiagonal() * design).eval();
        const auto qr = weighted.colPivHouseholderQr();
        if (qr.rank() < dimensions) {
          full_rank = false;
          break;
        }
        solution = qr.solve(weights.asDiagonal() * measured);
        const Eigen::VectorXd errors = design * solution - measured;
        for (int i = 0; i < count; ++i) {
          weights[i] = std::sqrt(std::min(
              1.0,
              options_.max_residual_rad / std::max(1e-9, std::abs(errors[i]))));
        }
      }
      if (!full_rank || !solution.allFinite()) {
        continue;
      }
      const double rms = (design * solution - measured).norm()
                       / std::sqrt(count);
      const double amplitude = periodic ? frequency * solution.tail<2>().norm()
                                        : 0;
      // 拒绝超物理速度的过拟合，而不把不合格模型标记 ready。
      if (std::abs(solution[1]) + amplitude > options_.max_speed_rps) {
        continue;
      }
      if (rms < best_error) {
        best_error = rms;
        best.setZero();
        best.head(dimensions) = solution;
        best_frequency = frequency;
      }
    }
    if (std::isfinite(best_error)) {
      coefficients_ = best;
      frequency_ = best_frequency;
      origin_ = origin;
    }
    residual_ = best_error;
    ready_ = span >= options_.min_span_s && count >= (options_.large ? 24 : 8)
          && best_error <= options_.max_residual_rad
          && (!options_.large || best_frequency > 0);
  }
  double RuneMotion::phase(double time) const {
    if (samples_.empty()) {
      throw std::logic_error("rune motion has no samples");
    }
    return coefficients_.dot(basis(time - origin_, frequency_));
  }
  double RuneMotion::speed(double time) const {
    if (samples_.empty()) {
      throw std::logic_error("rune motion has no samples");
    }
    const double angle = frequency_ * (time - origin_);
    return coefficients_[1] - frequency_ * coefficients_[2] * std::sin(angle)
         + frequency_ * coefficients_[3] * std::cos(angle);
  }
  bool RuneMotion::ready() const noexcept {
    return ready_;
  }
  double RuneMotion::residual() const noexcept {
    return residual_;
  }
  double RuneMotion::bladeOffset() const noexcept {
    return offset_;
  }
  bool RuneMotion::initialized() const noexcept {
    return !samples_.empty();
  }
}  // namespace pure::autoaim::predictor
