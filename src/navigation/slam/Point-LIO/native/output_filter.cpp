// Point-LIO output-state dynamics and IMU observation model.
// The state and filter are from the Point-LIO IKFoM sources in this module.
#include "filter.hpp"
#include "state_types.h"

namespace pure::slam::pointlio {
  namespace {
    using StateVector = Eigen::Matrix<double, 30, 1>;
    using StateMatrix = Eigen::Matrix<double, 30, 30>;

    StateVector dynamics(state_output& state, const input_ikfom&) {
      StateVector derivative = StateVector::Zero();
      derivative.segment<3>(0) = state.vel;
      derivative.segment<3>(3) = state.omg;
      derivative.segment<3>(12) = state.rot * state.acc + state.gravity;
      return derivative;
    }

    StateMatrix jacobian(state_output& state, const input_ikfom&) {
      StateMatrix matrix = StateMatrix::Zero();
      matrix.block<3, 3>(0, 12).setIdentity();
      matrix.block<3, 3>(3, 15).setIdentity();
      matrix.block<3, 3>(12, 3) = -state.rot * MTK::hat(state.acc);
      matrix.block<3, 3>(12, 18) = Eigen::Matrix3d(state.rot);
      matrix.block<3, 3>(12, 21).setIdentity();
      return matrix;
    }

    core::Pose3D toPose(const state_output& state) {
      return {state.pos, core::Quaterniond(Eigen::Matrix3d(state.rot))};
    }

    class OutputFilter final : public detail::Filter {
    public:
      explicit OutputFilter(OutputOptions options) : options_(options) {
      }

      void reset(const Config& c, const core::ImuSample& first) override {
        filter_ = {};
        state_output state;
        state.pos = c.initial_pose.position;
        state.rot = SO3(c.initial_pose.orientation.toRotationMatrix());
        state.gravity = core::Vec3d(0, 0, -c.gravity_mps2);
        state.acc = state.rot.inverse() * -state.gravity;
        for (int i = 0; i < 3; ++i) {
          if (std::abs(first.angular_velocity[i])
              < .99 * options_.gyro_saturation_rps) {
            state.omg[i] = first.angular_velocity[i];
          }
          if (std::abs(first.acceleration[i])
              < .99 * options_.acceleration_saturation_mps2) {
            state.acc[i] = first.acceleration[i];
          }
        }
        filter_.change_x(state);
        StateMatrix covariance = StateMatrix::Identity() * c.initial_covariance;
        filter_.change_P(covariance);

        noise_.setZero();
        noise_.block<3, 3>(12, 12).diagonal().setConstant(
            options_.velocity_random_walk_variance);
        noise_.block<3, 3>(15, 15).diagonal().setConstant(
            options_.gyro_random_walk_variance);
        noise_.block<3, 3>(18, 18).diagonal().setConstant(
            options_.acceleration_random_walk_variance);
        noise_.block<3, 3>(24, 24).diagonal().setConstant(c.gyro_bias_variance);
        noise_.block<3, 3>(27, 27).diagonal().setConstant(
            c.acceleration_bias_variance);

        lidar_variance_ = c.measurement_variance;
        filter_.init_dyn_share_modified_3h(
            dynamics, jacobian,
            [this](state_output& x, Eigen::Matrix3d, Eigen::Matrix3d,
                   esekfom::dyn_share_modified<double>& observation) {
              auto match = observe_(toPose(x));
              observation.valid = match.h.rows() > 0;
              if (!observation.valid) {
                return;
              }
              observation.h_x = Eigen::MatrixXd::Zero(match.h.rows(), 12);
              observation.h_x.leftCols(6) = match.h;
              observation.z = match.residual;
              // The IKFoM information-form branch receives precision.
              observation.M_Noise = match.h.rows() >= 30 ? 1. / lidar_variance_
                                                         : lidar_variance_;
            },
            [this](state_output& x,
                   esekfom::dyn_share_modified<double>& observation) {
              observation.z_IMU.head<3>() = imu_.angular_velocity - x.omg
                                          - x.bg;
              observation.z_IMU.tail<3>() = imu_.acceleration - x.acc - x.ba;
              observation.R_IMU.head<3>().setConstant(
                  options_.gyro_measurement_variance);
              observation.R_IMU.tail<3>().setConstant(
                  options_.acceleration_measurement_variance);
              for (int i = 0; i < 3; ++i) {
                observation.satu_check[i] = std::abs(imu_.angular_velocity[i])
                                         >= .99 * options_.gyro_saturation_rps;
                observation.satu_check[i + 3] =
                    std::abs(imu_.acceleration[i])
                    >= .99 * options_.acceleration_saturation_mps2;
              }
              for (int i = 0; i < 6; ++i) {
                if (observation.satu_check[i]) {
                  observation.z_IMU[i] = 0.;
                }
              }
            });
      }

      void predict(const core::ImuSample&, double dt) override {
        const input_ikfom empty;
        filter_.predict(dt, noise_, empty, true, true);
      }

      void observeImu(const core::ImuSample& sample) override {
        imu_ = sample;
        filter_.update_iterated_dyn_share_IMU();
      }

      bool update(const detail::Observe& observe) override {
        observe_ = observe;
        return filter_.update_iterated_dyn_share_modified();
      }

      core::Pose3D pose() const override {
        return toPose(filter_.get_x());
      }

      core::Vec3d velocity() const override {
        return filter_.get_x().vel;
      }

      core::Vec3d angularVelocity(const core::ImuSample&) const override {
        return filter_.get_x().omg;
      }

    private:
      esekfom::esekf<state_output, 30, input_ikfom> filter_;
      StateMatrix noise_;
      detail::Observe observe_;
      core::ImuSample imu_;
      OutputOptions options_;
      double lidar_variance_{};
    };
  }  // namespace

  std::unique_ptr<detail::Filter> makeOutputFilter(OutputOptions options) {
    return std::make_unique<OutputFilter>(options);
  }
}  // namespace pure::slam::pointlio
