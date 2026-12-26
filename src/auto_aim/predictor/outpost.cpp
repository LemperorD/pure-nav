#include "predictor/outpost.hpp"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace pure::autoaim::predictor {
  namespace {
    constexpr double kPi = 3.14159265358979323846;
    double wrap(double value) {
      return std::remainder(value, 2 * kPi);
    }
    bool valid(const ArmorObservation& value) {
      return value.class_id == 6 && value.color_id >= 0 && value.color_id <= 2
          && value.position.allFinite() && std::isfinite(value.yaw_rad)
          && std::isfinite(value.confidence) && value.confidence >= 0
          && value.confidence <= 1;
    }
  }  // namespace

  OutpostFilter::OutpostFilter(OutpostOptions options) : options_(options) {
    for (double value :
         {options.radius_m, options.position_std_m, options.yaw_std_rad,
          options.center_process_std, options.angular_acceleration_std,
          options.gate_distance_m, options.gate_yaw_rad,
          options.max_speed_rps}) {
      if (!std::isfinite(value) || value <= 0) {
        throw std::invalid_argument("invalid outpost parameter");
      }
    }
    if (!std::isfinite(options.height_offset_std_m)
        || options.height_offset_std_m < 0 || options.height_offset_std_m > 1
        || options.radius_m > 1 || options.gate_yaw_rad >= kPi / 3
        || options.max_speed_rps > 100) {
      throw std::invalid_argument(
          "invalid outpost geometry or association gate");
    }
  }

  void OutpostFilter::clear() {
    initialized_ = false;
    mask_ = 0;
    selected_ = 0;
    color_ = -1;
  }

  void OutpostFilter::initialize(const ArmorObservation& value) {
    if (!valid(value) || value.color_id == 2) {
      throw std::invalid_argument("outpost seed must be red/blue class 6");
    }
    state_ << value.position.x() + options_.radius_m * std::cos(value.yaw_rad),
        value.position.y() + options_.radius_m * std::sin(value.yaw_rad),
        value.position.z(), value.yaw_rad, 0, 0, 0;
    covariance_.setZero();
    // 车心由单板位置与朝向共同推得，保留 P0 的交叉相关。
    Eigen::Matrix<double, 7, 4> jacobian = Eigen::Matrix<double, 7, 4>::Zero();
    jacobian.topLeftCorner<3, 3>().setIdentity();
    jacobian(0, 3) = -options_.radius_m * std::sin(value.yaw_rad);
    jacobian(1, 3) = options_.radius_m * std::cos(value.yaw_rad);
    jacobian(3, 3) = 1;
    Eigen::Matrix4d noise = Eigen::Matrix4d::Identity()
                          * std::pow(options_.position_std_m, 2);
    noise(3, 3) = std::pow(options_.yaw_std_rad, 2);
    covariance_ = jacobian * noise * jacobian.transpose();
    covariance_(4, 4) = 100;
    // 高差在一次建轨内固定。未见面由先验表达不确定性，等高模式方差恒为零。
    covariance_.bottomRightCorner<2, 2>().diagonal().setConstant(
        std::pow(options_.height_offset_std_m, 2));
    initialized_ = true;
    color_ = value.color_id;
    mask_ = 1;
    selected_ = 0;
  }

  void OutpostFilter::predict(double dt) {
    if (!initialized_) {
      throw std::logic_error("outpost not initialized");
    }
    if (!std::isfinite(dt) || dt < 0 || dt > 60) {
      throw std::invalid_argument("invalid outpost dt");
    }
    Eigen::Matrix<double, 7, 7> f = Eigen::Matrix<double, 7, 7>::Identity();
    f(3, 4) = dt;
    state_ = f * state_;
    state_[3] = wrap(state_[3]);
    covariance_ = f * covariance_ * f.transpose();
    covariance_.topLeftCorner<3, 3>().diagonal().array() +=
        std::pow(options_.center_process_std, 2) * dt;
    const double q = std::pow(options_.angular_acceleration_std, 2);
    covariance_(3, 3) += q * dt * dt * dt / 3;
    covariance_(3, 4) += q * dt * dt / 2;
    covariance_(4, 3) += q * dt * dt / 2;
    covariance_(4, 4) += q * dt;
    mask_ = 0;
  }

  int OutpostFilter::update(const std::vector<ArmorObservation>& observations) {
    if (!initialized_) {
      throw std::logic_error("outpost not initialized");
    }
    if (observations.size() > 16) {
      throw std::invalid_argument("too many outpost observations");
    }
    struct Match {
      double cost;
      std::size_t observation;
      int face;
    };
    std::vector<Match> candidates;
    for (std::size_t i = 0; i < observations.size(); ++i) {
      const auto& value = observations[i];
      if (!valid(value) || (value.color_id != color_ && value.color_id != 2)) {
        continue;
      }
      for (int face = 0; face < 3; ++face) {
        const auto expected = armor(face);
        const double distance = (value.position - expected.head<3>()).norm();
        const double angle = std::abs(wrap(value.yaw_rad - expected[3]));
        if (distance < options_.gate_distance_m
            && angle < options_.gate_yaw_rad) {
          candidates.push_back({std::pow(distance / options_.position_std_m, 2)
                                    + std::pow(angle / options_.yaw_std_rad, 2),
                                i, face});
        }
      }
    }
    std::sort(candidates.begin(), candidates.end(),
              [](const auto& a, const auto& b) { return a.cost < b.cost; });
    std::vector<bool> used(observations.size(), false);
    double confidence = -1;
    int accepted = 0;
    for (const auto& match : candidates) {
      if (used[match.observation] || (mask_ & (1u << match.face))) {
        continue;
      }
      const auto& value = observations[match.observation];
      const auto expected = armor(match.face);
      const double theta = expected[3];
      const auto h = observationJacobian(match.face);
      Eigen::Matrix4d r = Eigen::Matrix4d::Identity()
                        * std::pow(options_.position_std_m, 2);
      r(3, 3) = std::pow(options_.yaw_std_rad, 2);
      Eigen::Vector4d residual;
      residual.head<3>() = value.position - expected.head<3>();
      residual[3] = wrap(value.yaw_rad - theta);
      const Eigen::Matrix4d s = h * covariance_ * h.transpose() + r;
      const auto ldlt = s.ldlt();
      if (ldlt.info() != Eigen::Success || !ldlt.isPositive()
          || residual.dot(ldlt.solve(residual)) > 25) {
        continue;
      }
      const Eigen::Matrix<double, 7, 4> k =
          covariance_ * h.transpose() * ldlt.solve(Eigen::Matrix4d::Identity());
      auto next = (state_ + k * residual).eval();
      if (!next.allFinite() || std::abs(next[4]) > options_.max_speed_rps) {
        continue;
      }
      next[3] = wrap(next[3]);
      const auto a = (Eigen::Matrix<double, 7, 7>::Identity() - k * h).eval();
      covariance_ = a * covariance_ * a.transpose() + k * r * k.transpose();
      covariance_ = ((covariance_ + covariance_.transpose()) * .5).eval();
      state_ = next;
      mask_ |= 1u << match.face;
      used[match.observation] = true;
      ++accepted;
      if (value.confidence > confidence) {
        confidence = value.confidence;
        selected_ = match.face;
      }
    }
    return accepted;
  }

  bool OutpostFilter::initialized() const noexcept {
    return initialized_;
  }
  Eigen::Vector4d OutpostFilter::armor(int face, double dt) const {
    if (!initialized_ || face < 0 || face >= 3 || !std::isfinite(dt) || dt < 0
        || dt > 60) {
      throw std::invalid_argument("invalid outpost armor query");
    }
    const double angle = state_[3] + state_[4] * dt + face * 2 * kPi / 3;
    return {state_[0] - options_.radius_m * std::cos(angle),
            state_[1] - options_.radius_m * std::sin(angle),
            state_[2] + (face == 0 ? 0 : state_[4 + face]), wrap(angle)};
  }
  Eigen::Matrix<double, 4, 7> OutpostFilter::observationJacobian(
      int face) const {
    const double theta = armor(face)[3];
    Eigen::Matrix<double, 4, 7> h = Eigen::Matrix<double, 4, 7>::Zero();
    h.topLeftCorner<3, 3>().setIdentity();
    h(0, 3) = options_.radius_m * std::sin(theta);
    h(1, 3) = -options_.radius_m * std::cos(theta);
    h(3, 3) = 1;
    if (face != 0) {
      h(2, 4 + face) = 1;
    }
    return h;
  }
  Eigen::Vector3d OutpostFilter::velocity(int face) const {
    const double angle = armor(face)[3];
    return {options_.radius_m * state_[4] * std::sin(angle),
            -options_.radius_m * state_[4] * std::cos(angle), 0};
  }
  const Eigen::Matrix<double, 7, 1>& OutpostFilter::state() const noexcept {
    return state_;
  }
  const Eigen::Matrix<double, 7, 7>& OutpostFilter::covariance()
      const noexcept {
    return covariance_;
  }
  unsigned OutpostFilter::observedMask() const noexcept {
    return mask_;
  }
  int OutpostFilter::selectedFace() const noexcept {
    return selected_;
  }
}  // namespace pure::autoaim::predictor
