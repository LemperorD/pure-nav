#include "vehicle_ekf.hpp"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace pure::autoaim::predictor {
  namespace {
    constexpr double kPi = 3.14159265358979323846;

    double wrap(double angle) {
      return std::remainder(angle, 2 * kPi);
    }

    bool valid(const ArmorObservation& observation) {
      return observation.position.allFinite()
          && std::isfinite(observation.yaw_rad)
          && std::isfinite(observation.confidence)
          && observation.confidence >= 0 && observation.confidence <= 1;
    }

    void checkFace(int face) {
      if (face < 0 || face >= 4) {
        throw std::out_of_range("armor face must be within [0,3]");
      }
    }
  }  // namespace

  VehicleEkf::VehicleEkf(VehicleEkfOptions options) : options_(options) {
    const double positive[]{options.initial_radius_m,
                            options.initial_radius_std_m,
                            options.initial_height_std_m,
                            options.acceleration_std,
                            options.angular_acceleration_std,
                            options.position_std_m,
                            options.yaw_std_rad,
                            options.gate_distance_m,
                            options.gate_yaw_rad,
                            options.gate_mahalanobis_sq,
                            options.min_radius_m,
                            options.max_radius_m,
                            options.max_height_difference_m,
                            options.radius_ready_std_m,
                            options.height_ready_std_m};
    for (const double value : positive) {
      if (!std::isfinite(value) || value <= 0 || value > 1e4) {
        throw std::invalid_argument("invalid vehicle EKF positive parameter");
      }
    }
    if (!std::isfinite(options.geometry_process_std)
        || options.geometry_process_std < 0 || options.geometry_process_std > 1
        || options.min_radius_m >= options.max_radius_m
        || options.initial_radius_m < options.min_radius_m
        || options.initial_radius_m > options.max_radius_m
        || options.gate_yaw_rad >= kPi / 2
        || options.min_geometry_observations == 0) {
      throw std::invalid_argument("invalid vehicle EKF geometry or gate");
    }
  }

  void VehicleEkf::clear() {
    initialized_ = false;
    state_.setZero();
    covariance_.setZero();
    observation_counts_ = {};
    observed_mask_ = 0;
    selected_face_ = 0;
    class_id_ = color_id_ = -1;
  }

  void VehicleEkf::initialize(const ArmorObservation& observation) {
    if (!valid(observation)) {
      throw std::invalid_argument("invalid initial armor observation");
    }
    clear();
    const double yaw = wrap(observation.yaw_rad);
    const double r = options_.initial_radius_m;
    state_ << observation.position.x() + r * std::cos(yaw), 0,
        observation.position.y() + r * std::sin(yaw), 0,
        observation.position.z(), 0, yaw, 0, r, r, 0;

    // 初次观测只确定 p=c-r*n；将量测、半径先验经雅可比传到整车状态，
    // 保留 c 与 r/theta 的相关性，避免静止单板被反复更新成半径已知。
    VehicleCovariance prior = VehicleCovariance::Zero();
    const double pos_var = options_.position_std_m * options_.position_std_m;
    prior.diagonal() << pos_var, 4, pos_var, 4, pos_var, 1,
        options_.yaw_std_rad * options_.yaw_std_rad, 25,
        options_.initial_radius_std_m * options_.initial_radius_std_m,
        options_.initial_radius_std_m * options_.initial_radius_std_m,
        options_.initial_height_std_m * options_.initial_height_std_m;
    VehicleCovariance transform = VehicleCovariance::Identity();
    transform(0, 6) = -r * std::sin(yaw);
    transform(2, 6) = r * std::cos(yaw);
    transform(0, 8) = std::cos(yaw);
    transform(2, 8) = std::sin(yaw);
    covariance_ = transform * prior * transform.transpose();
    initialized_ = true;
    class_id_ = observation.class_id;
    color_id_ = observation.color_id;
    observed_mask_ = 1;
    observation_counts_[0] = 1;
  }

  void VehicleEkf::predict(double dt) {
    if (!initialized_) {
      throw std::logic_error("vehicle EKF must be initialized");
    }
    if (!std::isfinite(dt) || dt < 0 || dt > 60) {
      throw std::invalid_argument("vehicle EKF dt must be within [0,60] s");
    }
    VehicleCovariance f = VehicleCovariance::Identity();
    VehicleCovariance q = VehicleCovariance::Zero();
    for (const int p : {0, 2, 4, 6}) {
      f(p, p + 1) = dt;
      const double noise = p == 6 ? options_.angular_acceleration_std
                                  : options_.acceleration_std;
      const double variance = noise * noise;
      q(p, p) = variance * dt * dt * dt / 3;
      q(p, p + 1) = q(p + 1, p) = variance * dt * dt / 2;
      q(p + 1, p + 1) = variance * dt;
    }
    for (const int p : {8, 9, 10}) {
      q(p, p) = options_.geometry_process_std * options_.geometry_process_std
              * dt;
    }
    state_ = f * state_;
    state_[6] = wrap(state_[6]);
    covariance_ = (f * covariance_ * f.transpose() + q).eval();
    covariance_ = ((covariance_ + covariance_.transpose()) * 0.5).eval();
    observed_mask_ = 0;
  }

  Eigen::Vector4d VehicleEkf::armor(int face) const {
    checkFace(face);
    const double yaw = wrap(state_[6] + face * kPi / 2);
    const double r = state_[8 + face % 2];
    return {state_[0] - r * std::cos(yaw), state_[2] - r * std::sin(yaw),
            state_[4] + (face % 2 ? state_[10] : 0), yaw};
  }

  VehicleEkf::MeasurementJacobian VehicleEkf::jacobian(int face) const {
    checkFace(face);
    const double yaw = state_[6] + face * kPi / 2;
    const double r = state_[8 + face % 2];
    MeasurementJacobian h = MeasurementJacobian::Zero();
    h(0, 0) = h(1, 2) = h(2, 4) = h(3, 6) = 1;
    h(0, 6) = r * std::sin(yaw);
    h(1, 6) = -r * std::cos(yaw);
    h(0, 8 + face % 2) = -std::cos(yaw);
    h(1, 8 + face % 2) = -std::sin(yaw);
    h(2, 10) = face % 2;
    return h;
  }

  Eigen::Vector3d VehicleEkf::armorVelocity(int face) const {
    const auto plate = armor(face);
    const double r = state_[8 + face % 2];
    return {state_[1] + r * state_[7] * std::sin(plate[3]),
            state_[3] - r * state_[7] * std::cos(plate[3]), state_[5]};
  }

  Eigen::Matrix4d VehicleEkf::armorCovariance(int face) const {
    const auto h = jacobian(face);
    return h * covariance_ * h.transpose();
  }

  Eigen::Matrix4d VehicleEkf::measurementCovariance() const {
    Eigen::Matrix4d r = Eigen::Matrix4d::Identity() * options_.position_std_m
                      * options_.position_std_m;
    r(3, 3) = options_.yaw_std_rad * options_.yaw_std_rad;
    return r;
  }

  bool VehicleEkf::physical(const VehicleVector& state) const {
    return state.allFinite() && state[8] >= options_.min_radius_m
        && state[8] <= options_.max_radius_m
        && state[9] >= options_.min_radius_m
        && state[9] <= options_.max_radius_m
        && std::abs(state[10]) <= options_.max_height_difference_m;
  }

  bool VehicleEkf::correct(const ArmorObservation& observation, int face) {
    const auto h = jacobian(face);
    const Eigen::Matrix4d r = measurementCovariance();
    const Eigen::Matrix4d s = h * covariance_ * h.transpose() + r;
    const Eigen::LDLT<Eigen::Matrix4d> decomposition(s);
    if (decomposition.info() != Eigen::Success || !decomposition.isPositive()) {
      return false;
    }
    Eigen::Vector4d residual;
    residual << observation.position, observation.yaw_rad;
    residual -= armor(face);
    residual[3] = wrap(residual[3]);
    const Eigen::Matrix<double, 11, 4> k =
        decomposition.solve((covariance_ * h.transpose()).transpose())
            .transpose();
    VehicleVector next = state_ + k * residual;
    next[6] = wrap(next[6]);
    if (!physical(next)) {
      return false;
    }
    const VehicleCovariance a = VehicleCovariance::Identity() - k * h;
    const VehicleCovariance p = a * covariance_ * a.transpose()
                              + k * r * k.transpose();
    if (!p.allFinite()) {
      return false;
    }
    state_ = next;
    covariance_ = ((p + p.transpose()) * 0.5).eval();
    observed_mask_ |= static_cast<std::uint8_t>(1U << face);
    ++observation_counts_[face % 2];
    return true;
  }

  std::vector<int> VehicleEkf::update(
      const std::vector<ArmorObservation>& observations) {
    if (!initialized_) {
      throw std::logic_error("vehicle EKF must be initialized");
    }
    if (observations.size() > 16) {
      throw std::invalid_argument(
          "vehicle EKF accepts at most 16 observations");
    }
    const double infinity = std::numeric_limits<double>::infinity();
    std::vector<std::array<double, 4>> costs(observations.size());
    for (std::size_t i = 0; i < observations.size(); ++i) {
      costs[i].fill(infinity);
      const auto& observation = observations[i];
      if (!valid(observation) || observation.class_id != class_id_
          || (color_id_ >= 0 && observation.color_id != color_id_
              && observation.color_id != 2)) {
        continue;
      }
      for (int face = 0; face < 4; ++face) {
        // 初始化面或本帧已经更新过的面不能重复使用另一检测再更新。
        if (observed_mask_ & (1U << face)) {
          continue;
        }
        Eigen::Vector4d residual;
        residual << observation.position, observation.yaw_rad;
        residual -= armor(face);
        residual[3] = wrap(residual[3]);
        if (residual.head<3>().norm() > options_.gate_distance_m
            || std::abs(residual[3]) > options_.gate_yaw_rad) {
          continue;
        }
        const auto h = jacobian(face);
        const Eigen::Matrix4d s = h * covariance_ * h.transpose()
                                + measurementCovariance();
        const Eigen::LDLT<Eigen::Matrix4d> decomposition(s);
        if (decomposition.info() != Eigen::Success
            || !decomposition.isPositive()) {
          continue;
        }
        const double cost = residual.dot(decomposition.solve(residual));
        if (std::isfinite(cost) && cost <= options_.gate_mahalanobis_sq) {
          costs[i][face] = cost;
        }
      }
    }

    // 四个面固定，穷举一对一分配最多 17^4 种；同一个检测不能被两面使用。
    // 先最大化门内匹配数，再最小化总创新代价，关联均以本帧同一先验计算。
    std::array<int, 4> assignment{-1, -1, -1, -1}, best = assignment;
    std::vector<bool> used(observations.size(), false);
    int best_count = -1;
    double best_cost = infinity;
    const auto search = [&](const auto& self, int face, int count,
                            double cost) -> void {
      if (face == 4) {
        if (count > best_count || (count == best_count && cost < best_cost)) {
          best_count = count;
          best_cost = cost;
          best = assignment;
        }
        return;
      }
      assignment[face] = -1;
      self(self, face + 1, count, cost);
      for (std::size_t i = 0; i < observations.size(); ++i) {
        if (!used[i] && std::isfinite(costs[i][face])) {
          used[i] = true;
          assignment[face] = static_cast<int>(i);
          self(self, face + 1, count + 1, cost + costs[i][face]);
          used[i] = false;
        }
      }
    };
    search(search, 0, 0, 0);

    std::vector<int> matches(observations.size(), -1);
    double best_confidence = -1;
    for (int face = 0; face < 4; ++face) {
      const int i = best[face];
      if (i >= 0 && correct(observations[i], face)) {
        matches[i] = face;
        if (observations[i].confidence > best_confidence) {
          best_confidence = observations[i].confidence;
          selected_face_ = face;
        }
      }
    }
    return matches;
  }

  bool VehicleEkf::initialized() const noexcept {
    return initialized_;
  }
  const VehicleVector& VehicleEkf::state() const noexcept {
    return state_;
  }
  const VehicleCovariance& VehicleEkf::covariance() const noexcept {
    return covariance_;
  }
  const std::array<std::uint64_t, 2>& VehicleEkf::observationCounts()
      const noexcept {
    return observation_counts_;
  }
  std::array<bool, 3> VehicleEkf::geometryReady() const {
    const bool a = observation_counts_[0] >= options_.min_geometry_observations;
    const bool b = observation_counts_[1] >= options_.min_geometry_observations;
    return {
        a && covariance_(8, 8) <= std::pow(options_.radius_ready_std_m, 2),
        b && covariance_(9, 9) <= std::pow(options_.radius_ready_std_m, 2),
        a && b
            && covariance_(10, 10) <= std::pow(options_.height_ready_std_m, 2)};
  }
  std::uint8_t VehicleEkf::observedFaceMask() const noexcept {
    return observed_mask_;
  }
  int VehicleEkf::selectedFace() const noexcept {
    return selected_face_;
  }

}  // namespace pure::autoaim::predictor
