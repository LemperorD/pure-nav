#include "constant_velocity.hpp"

#include <Eigen/LU>
#include <cmath>

namespace pure::autoaim::predictor {
  namespace {
    using State = Eigen::Matrix<double, 6, 1>;
    using Cov = Eigen::Matrix<double, 6, 6>;

    /// @brief 恒速模型状态转移矩阵。
    Cov transfer(double dt) {
      Cov f = Cov::Identity();
      f.topRightCorner<3, 3>() = Eigen::Matrix3d::Identity() * dt;
      return f;
    }

    /// @brief 离散白噪声加速度过程噪声协方差。
    Cov processCovariance(double dt, double process_noise) {
      const double q = process_noise * process_noise;
      const double dt2 = dt * dt;
      Cov cov = Cov::Zero();
      cov.topLeftCorner<3, 3>() = Eigen::Matrix3d::Identity()
                                * (q * dt2 * dt / 3.0);
      cov.topRightCorner<3, 3>() = Eigen::Matrix3d::Identity()
                                 * (q * dt2 / 2.0);
      cov.bottomLeftCorner<3, 3>() = Eigen::Matrix3d::Identity()
                                   * (q * dt2 / 2.0);
      cov.bottomRightCorner<3, 3>() = Eigen::Matrix3d::Identity() * (q * dt);
      return cov;
    }
  }  // namespace

  bool triangulate(double fx, double fy, double cx, double cy, double width_px,
                   double height_px, double u, double v, double target_width,
                   double target_height, Eigen::Vector3d& point) {
    if (!(fx > 0) || !(fy > 0)) {
      return false;
    }
    double depth_sum = 0;
    int depth_count = 0;
    if (width_px > 1e-6 && target_width > 0) {
      depth_sum += fx * target_width / width_px;
      ++depth_count;
    }
    if (height_px > 1e-6 && target_height > 0) {
      depth_sum += fy * target_height / height_px;
      ++depth_count;
    }
    if (depth_count == 0) {
      return false;
    }
    const double depth = depth_sum / depth_count;
    if (!(depth > 0) || !std::isfinite(depth)) {
      return false;
    }
    point = Eigen::Vector3d((u - cx) * depth / fx, (v - cy) * depth / fy,
                            depth);
    return true;
  }

  Filter::Filter(double process_noise, double measurement_noise)
      : process_noise_(process_noise), measurement_noise_(measurement_noise) {
    state_.setZero();
    covariance_ = Cov::Zero();
  }

  void Filter::reset(const Eigen::Vector3d& position) {
    initialized_ = true;
    state_.head<3>() = position;
    state_.tail<3>().setZero();
    covariance_ = Cov::Zero();
    covariance_.topLeftCorner<3, 3>() = Eigen::Matrix3d::Identity()
                                      * measurement_noise_ * measurement_noise_;
    covariance_.bottomRightCorner<3, 3>() = Eigen::Matrix3d::Identity() * 100.0;
  }

  void Filter::predict(double dt) {
    if (!initialized_ || !(dt > 0)) {
      return;
    }
    const Cov f = transfer(dt);
    state_ = f * state_;
    covariance_ = f * covariance_ * f.transpose()
                + processCovariance(dt, process_noise_);
  }

  void Filter::update(const Eigen::Vector3d& position) {
    if (!initialized_) {
      reset(position);
      return;
    }
    Eigen::Matrix<double, 3, 6> h = Eigen::Matrix<double, 3, 6>::Zero();
    h.leftCols<3>() = Eigen::Matrix3d::Identity();
    const Eigen::Matrix3d r = Eigen::Matrix3d::Identity() * measurement_noise_
                            * measurement_noise_;
    const Eigen::Matrix3d s = h * covariance_ * h.transpose() + r;
    const Eigen::Matrix<double, 6, 3> k = covariance_ * h.transpose()
                                        * s.inverse();
    const Eigen::Vector3d residual = position - state_.head<3>();
    state_ += k * residual;
    covariance_ = (Cov::Identity() - k * h) * covariance_;
  }

  void Filter::updateVelocity(const Eigen::Vector3d& velocity,
                              double variance) {
    if (!initialized_ || !velocity.allFinite() || !(variance > 0)
        || !std::isfinite(variance)) {
      return;
    }
    Eigen::Matrix<double, 3, 6> h = Eigen::Matrix<double, 3, 6>::Zero();
    h.rightCols<3>() = Eigen::Matrix3d::Identity();
    const Eigen::Matrix3d r = Eigen::Matrix3d::Identity() * variance;
    const Eigen::Matrix3d s = h * covariance_ * h.transpose() + r;
    const Eigen::Matrix<double, 6, 3> k = covariance_ * h.transpose()
                                        * s.inverse();
    const Eigen::Vector3d residual = velocity - state_.tail<3>();
    state_ += k * residual;
    const Cov identity = Cov::Identity();
    covariance_ = (identity - k * h) * covariance_
                    * (identity - k * h).transpose()
                + k * r * k.transpose();
  }

  Eigen::Vector3d Filter::position() const {
    return state_.head<3>();
  }

  Eigen::Vector3d Filter::velocity() const {
    return state_.tail<3>();
  }

  bool Filter::initialized() const noexcept {
    return initialized_;
  }

}  // namespace pure::autoaim::predictor
