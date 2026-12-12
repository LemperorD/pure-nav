#pragma once

#include <type_traits>

#include "filter.hpp"
#include "state.hpp"

namespace pure::slam::pointlio_new {
  /// @brief 将等方差点面观测正交压缩到至多六行，保留位姿信息。
  void compressObservation(detail::Observation& observation);

  /**
   * @brief Point-LIO 右扰动误差状态滤波器。每组同一时刻的点只线性化一次。
   * @tparam State InputState 或 OutputState，决定状态布局和 IMU 的角色。
   * @pre 首次使用前调用 reset，配置由 Point-LIO 参数加载器校验。
   */
  template <class State>
  class Ikfom final : public detail::Filter {
    static constexpr bool kOutput = std::is_same_v<State, OutputState>;
    static_assert(kOutput || std::is_same_v<State, InputState>);
    using Error = Eigen::Matrix<double, State::kSize, 1>;
    using Covariance = Eigen::Matrix<double, State::kSize, State::kSize>;

  public:
    /// @brief 输出模型使用指定的饱和门限与随机游走方差。
    explicit Ikfom(OutputOptions options = {}) : options_(options) {
    }

    /// @brief 重置状态和协方差。首帧饱和轴按静止假设初始化。
    void reset(const Config& config, const core::ImuSample& first) override {
      state_ = {};
      state_.pose = config.initial_pose;
      state_.lidar_in_base = config.lidar_in_base;
      state_.gravity.z() = -config.gravity_mps2;
      covariance_.setIdentity();
      covariance_ *= config.initial_covariance;
      lidar_variance_ = config.measurement_variance;

      noise_.setZero();
      noise_.segment(State::kGyroBias, 3)
          .setConstant(config.gyro_bias_variance);
      noise_.segment(State::kAccelBias, 3)
          .setConstant(config.acceleration_bias_variance);
      if constexpr (kOutput) {
        state_.specific_force = state_.pose.orientation.conjugate()
                              * (-state_.gravity);
        for (int axis = 0; axis < 3; ++axis) {
          if (usable(first.angular_velocity[axis],
                     options_.gyro_saturation_rps)) {
            state_.angular_velocity[axis] = first.angular_velocity[axis];
          }
          if (usable(first.acceleration[axis],
                     options_.acceleration_saturation_mps2)) {
            state_.specific_force[axis] = first.acceleration[axis];
          }
        }
        noise_.segment(State::kVelocity, 3)
            .setConstant(options_.velocity_random_walk_variance);
        noise_.segment(State::kAngularVelocity, 3)
            .setConstant(options_.gyro_random_walk_variance);
        noise_.segment(State::kSpecificForce, 3)
            .setConstant(options_.acceleration_random_walk_variance);
      } else {
        noise_.segment(State::kRotation, 3).setConstant(config.gyro_variance);
        noise_.segment(State::kVelocity, 3)
            .setConstant(config.acceleration_variance);
      }
    }

    /// @brief 按时间间隔 dt（秒）推进名义状态和误差协方差。
    void predict(const core::ImuSample& sample, double dt) override {
      core::Vec3d omega, force;
      if constexpr (kOutput) {
        omega = state_.angular_velocity;
        force = state_.specific_force;
      } else {
        omega = sample.angular_velocity - state_.gyro_bias;
        force = sample.acceleration - state_.accel_bias;
      }

      const core::Vec3d angle = omega * dt;
      const auto rotation = expSO3(angle);
      auto& pose = state_.pose;
      pose.position += state_.velocity * dt;
      state_.velocity += (pose.orientation * force + state_.gravity) * dt;
      pose.orientation = (pose.orientation * rotation).normalized();

      // 沿用 Point-LIO 的离散化顺序，在传播后的姿态上计算 F。
      propagateCovariance(dt, angle, rotation, force);
    }

    /// @brief 在真实 IMU 时间戳同化未饱和的轴。输入模型无需重复观测。
    void observeImu(const core::ImuSample& sample) override {
      if constexpr (kOutput) {
        Error delta = Error::Zero();
        correctImu(sample.angular_velocity, state_.angular_velocity,
                   state_.gyro_bias, State::kAngularVelocity, State::kGyroBias,
                   options_.gyro_saturation_rps,
                   options_.gyro_measurement_variance, delta);
        correctImu(sample.acceleration, state_.specific_force,
                   state_.accel_bias, State::kSpecificForce, State::kAccelBias,
                   options_.acceleration_saturation_mps2,
                   options_.acceleration_measurement_variance, delta);
        inject(delta);
      }
    }

    /// @brief 使用世界系平移和机体系旋转的点面雅可比。无有效观测时返回 false。
    bool update(const detail::Observe& observe) override {
      auto observation = observe(state_.pose);
      if (observation.h.rows() == 0 || observation.h.cols() != 6
          || observation.h.rows() != observation.residual.size()
          || !observation.h.allFinite() || !observation.residual.allFinite()) {
        return false;
      }
      compressObservation(observation);
      Error delta = Error::Zero();
      Error h = Error::Zero();
      for (Eigen::Index row = 0; row < observation.h.rows(); ++row) {
        h.template head<6>() = observation.h.row(row).transpose();
        correct(h, observation.residual[row], lidar_variance_, delta);
      }
      inject(delta);
      return true;
    }

    /// @brief 返回 IMU 在世界系的位姿。
    core::Pose3D pose() const override {
      return state_.pose;
    }

    /// @brief 返回世界系速度，m/s。
    core::Vec3d velocity() const override {
      return state_.velocity;
    }

    /// @brief 输出模型返回估计角速度，输入模型沿用陀螺仪读数，rad/s。
    core::Vec3d angularVelocity(const core::ImuSample& sample) const override {
      if constexpr (kOutput) {
        return state_.angular_velocity;
      }
      return sample.angular_velocity;
    }

  private:
    static bool usable(double value, double limit) {
      // 与原实现一致，预留 1% 量程避免接近削顶的样本污染估计。
      return std::abs(value) < 0.99 * limit;
    }

    void propagateCovariance(double dt, const core::Vec3d& angle,
                             const core::Quaterniond& rotation,
                             const core::Vec3d& force) {
      const Eigen::Matrix3d r = state_.pose.orientation.toRotationMatrix();
      const Eigen::Matrix3d transport = rotation.conjugate().toRotationMatrix();
      const Eigen::Matrix3d tilt = -dt * r * skew(force);
      const Eigen::Matrix3d gyro = dt * rightJacobian(angle);
      const Eigen::Matrix3d accel = dt * r;

      // F 只有位置、姿态、速度三组行偏离单位阵。直接计算 F X，
      // 保留每一列的互协方差，避免两次完整的稠密矩阵乘法。
      auto apply = [&](const Covariance& x) {
        Covariance result = x;
        auto rows = [&x](int index) { return x.template middleRows<3>(index); };
        auto position = result.template middleRows<3>(State::kPosition);
        auto attitude = result.template middleRows<3>(State::kRotation);
        auto velocity = result.template middleRows<3>(State::kVelocity);
        position += dt * rows(State::kVelocity);
        attitude.noalias() = transport * rows(State::kRotation);
        velocity.noalias() += tilt * rows(State::kRotation);
        velocity += dt * rows(State::kGravity);

        // 去偏读数对偏置的导数为负，输出模型直接使用运动状态。
        if constexpr (kOutput) {
          attitude.noalias() += gyro * rows(State::kAngularVelocity);
          velocity.noalias() += accel * rows(State::kSpecificForce);
        } else {
          attitude.noalias() -= gyro * rows(State::kGyroBias);
          velocity.noalias() -= accel * rows(State::kAccelBias);
        }
        return result;
      };

      // (F (F P)ᵀ)ᵀ = F P Fᵀ，两次左乘共用同一套块运算。
      const Covariance fp = apply(covariance_);
      covariance_ = apply(fp.transpose()).transpose();
      covariance_.diagonal() += noise_ * (dt * dt);
    }

    // z = x + b + n。每行雅可比只有运动状态和偏置两个非零项。
    void correctImu(const core::Vec3d& measured, const core::Vec3d& estimated,
                    const core::Vec3d& bias, int motion_index, int bias_index,
                    double limit, double variance, Error& delta) {
      for (int axis = 0; axis < 3; ++axis) {
        if (!usable(measured[axis], limit)) {
          continue;
        }
        Error h = Error::Zero();
        h[motion_index + axis] = 1.;
        h[bias_index + axis] = 1.;
        const double residual = measured[axis] - estimated[axis] - bias[axis];
        correct(h, residual, variance, delta);
      }
    }

    // 各行噪声独立。在同一切空间累积增量，扣除前几行已解释的残差，
    // 与整组一次求解等价，避免逐行旋转造成线性化点漂移。
    void correct(const Error& h, double residual, double variance,
                 Error& delta) {
      const Error projected = covariance_ * h;
      const double innovation = h.dot(projected) + variance;
      delta += projected * ((residual - h.dot(delta)) / innovation);
      covariance_.noalias() -= (projected * projected.transpose()) / innovation;
    }

    // 欧氏块直接相加，两个 SO(3) 块均用右乘指数映射注入误差。
    void inject(const Error& delta) {
      auto& pose = state_.pose;
      pose.position += delta.segment(State::kPosition, 3);
      pose.orientation = (pose.orientation
                          * expSO3(delta.segment(State::kRotation, 3)))
                             .normalized();
      auto& extrinsic = state_.lidar_in_base;
      extrinsic.orientation =
          (extrinsic.orientation
           * expSO3(delta.segment(State::kExtrinsicRotation, 3)))
              .normalized();
      extrinsic.position += delta.segment(State::kExtrinsicTranslation, 3);
      state_.velocity += delta.segment(State::kVelocity, 3);
      state_.gravity += delta.segment(State::kGravity, 3);
      state_.gyro_bias += delta.segment(State::kGyroBias, 3);
      state_.accel_bias += delta.segment(State::kAccelBias, 3);
      if constexpr (kOutput) {
        state_.angular_velocity += delta.segment(State::kAngularVelocity, 3);
        state_.specific_force += delta.segment(State::kSpecificForce, 3);
      }
    }

    State state_;
    Covariance covariance_;
    Error noise_;
    double lidar_variance_{};
    OutputOptions options_;
  };
}  // namespace pure::slam::pointlio_new
