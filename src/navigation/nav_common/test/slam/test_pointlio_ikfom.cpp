#include <Eigen/Cholesky>
#include <cmath>
#include <limits>

#include "slam/Point-LIO-new/filter.hpp"
#include "slam/Point-LIO-new/state.hpp"
#include "test_helpers.hpp"

namespace {
  using pure::slam::detail::Filter;
  using pure::slam::detail::Observation;
  namespace pointlio = pure::slam::pointlio_new;

  void checkLidar(Filter& filter) {
    slam::Config config;
    config.initial_covariance = .25;
    config.measurement_variance = .03;
    config.initial_pose.orientation = Eigen::AngleAxisd(.6,
                                                        core::Vec3d::UnitY());

    // 覆盖单行、QR 分界和上游两个信息形式分界，最后一组刻意降秩。
    for (int count : {1, 6, 7, 24, 30, 100}) {
      filter.reset(config, {});
      Observation observation;
      observation.h.resize(count, 6);
      observation.residual.resize(count);
      for (int i = 0; i < count; ++i) {
        for (int j = 0; j < 6; ++j) {
          observation.h(i, j) = std::sin((i + 1) * (j + 1) * .7);
        }
        observation.residual[i] = .01 * std::cos(.3 * i);
      }
      if (count == 100) {
        observation.h.rightCols(3).setZero();
      }

      // 独立计算整组 Kalman 增益，验证噪声权重、序贯残差和右扰动方向。
      const auto& h = observation.h;
      Eigen::MatrixXd innovation = config.initial_covariance * h
                                 * h.transpose();
      innovation.diagonal().array() += config.measurement_variance;
      const Eigen::VectorXd delta = config.initial_covariance * h.transpose()
                                  * innovation.ldlt().solve(
                                      observation.residual);
      const core::Vec3d angle = delta.tail<3>();
      const auto expected = config.initial_pose.orientation
                          * Eigen::AngleAxisd(angle.norm(), angle.normalized());
      int calls = 0;
      check(filter.update([&](const auto&) {
        ++calls;
        return observation;
      }),
            "valid lidar group rejected");
      check(calls == 1, "point group must be linearized once");
      check((filter.pose().position - delta.head<3>()).norm() < 1e-11,
            "translation differs from batch update");
      check(filter.pose().orientation.angularDistance(expected) < 1e-11,
            "rotation differs from batch update");

      const auto before = filter.pose();
      check(!filter.update([](const auto&) { return Observation{}; }),
            "empty match accepted");
      observation.residual[0] = std::numeric_limits<double>::quiet_NaN();
      check(!filter.update([&](const auto&) { return observation; }),
            "non-finite match accepted");
      check(filter.pose().position == before.position
                && filter.pose().orientation.coeffs()
                       == before.orientation.coeffs(),
            "invalid match changed state");
    }
  }

  void checkPrediction(Filter& filter) {
    slam::Config config;
    core::ImuSample sample;
    sample.acceleration.z() = config.gravity_mps2;
    sample.angular_velocity.x() = 1e-6;
    filter.reset(config, sample);
    constexpr double dt = .01;
    filter.predict(sample, dt);
    check(std::abs(filter.pose().orientation.x() - 5e-9) < 1e-15,
          "lost small rotation");
    check(filter.velocity().norm() < 1e-12, "gravity compensation");

    // P_vp = dt I，P_pp = (1 + dt²) I。位置观测应通过互协方差修正速度。
    Observation observation;
    observation.h = Eigen::MatrixXd::Identity(1, 6);
    observation.residual = Eigen::VectorXd::Ones(1);
    filter.update([&](const auto&) { return observation; });
    const double expected = dt / (1. + dt * dt + config.measurement_variance);
    check(std::abs(filter.velocity().x() - expected) < 1e-12,
          "missing velocity cross covariance");
  }

  // 以完整 F P Fᵀ 为参照，连续转动和加速后用同一个残差检查交叉增益。
  void checkDensePropagation(Filter& filter, bool output) {
    slam::Config config;
    config.initial_covariance = .3;
    core::ImuSample sample;
    sample.angular_velocity = {.4, -.2, .8};
    sample.acceleration = {.6, .1, 9.7};
    filter.reset(config, sample);

    const int size = output ? 30 : 24;
    Eigen::MatrixXd p = config.initial_covariance
                      * Eigen::MatrixXd::Identity(size, size);
    Eigen::VectorXd q = Eigen::VectorXd::Zero(size);
    const int bias = output ? 24 : 15;
    q.segment<3>(bias).setConstant(config.gyro_bias_variance);
    q.segment<3>(bias + 3).setConstant(config.acceleration_bias_variance);
    if (output) {
      const pointlio::OutputOptions options;
      q.segment<3>(12).setConstant(options.velocity_random_walk_variance);
      q.segment<3>(15).setConstant(options.gyro_random_walk_variance);
      q.segment<3>(18).setConstant(options.acceleration_random_walk_variance);
    } else {
      q.segment<3>(3).setConstant(config.gyro_variance);
      q.segment<3>(12).setConstant(config.acceleration_variance);
    }

    for (double dt : {.01, .025, .005, .03}) {
      filter.predict(sample, dt);
      const core::Vec3d angle = dt * sample.angular_velocity;
      const auto r = filter.pose().orientation.toRotationMatrix();
      const double sign = output ? 1. : -1.;
      Eigen::MatrixXd f = Eigen::MatrixXd::Identity(size, size);
      f.block<3, 3>(0, 12).diagonal().setConstant(dt);
      f.block<3, 3>(3, 3) = pointlio::expSO3(-angle).toRotationMatrix();
      f.block<3, 3>(3, 15) = sign * dt * pointlio::rightJacobian(angle);
      f.block<3, 3>(12, 3) = -dt * r * pointlio::skew(sample.acceleration);
      f.block<3, 3>(12, 18) = sign * dt * r;
      f.block<3, 3>(12, 21).diagonal().setConstant(dt);
      p = f * p * f.transpose();
      p.diagonal() += dt * dt * q;
    }

    Observation obs;
    obs.h = Eigen::MatrixXd::Identity(6, 6);
    obs.residual = Eigen::VectorXd::LinSpaced(6, -.03, .04);
    Eigen::MatrixXd innovation = p.topLeftCorner(6, 6);
    innovation.diagonal().array() += config.measurement_variance;
    const Eigen::VectorXd delta = p.leftCols(6)
                                * innovation.ldlt().solve(obs.residual);
    const auto pose = filter.pose();
    const auto velocity = filter.velocity();
    const auto expected = pose.orientation
                        * pointlio::expSO3(delta.segment<3>(3));
    check(filter.update([&](const auto&) { return obs; }),
          "dense reference update");
    check((filter.pose().position - pose.position - delta.head<3>()).norm()
                  < 1e-12
              && filter.pose().orientation.angularDistance(expected) < 1e-12
              && (filter.velocity() - velocity - delta.segment<3>(12)).norm()
                     < 1e-12,
          "block propagation differs from dense reference");
    if (output) {
      check((filter.angularVelocity(sample) - sample.angular_velocity
             - delta.segment<3>(15))
                    .norm()
                < 1e-12,
            "angular cross covariance");
    }
  }

  void checkSaturation() {
    pointlio::OutputOptions options;
    options.gyro_saturation_rps = 10.;
    options.acceleration_saturation_mps2 = 20.;
    auto filter = pointlio::makeOutputFilter(options);
    slam::Config config;
    core::ImuSample sample;
    sample.angular_velocity.x() = -9.9;
    sample.acceleration.z() = 19.8;
    filter->reset(config, sample);
    sample.angular_velocity.y() = .21;
    sample.acceleration.x() = .42;
    filter->observeImu(sample);
    // 初始运动和偏置方差均为 1，观测方差为 0.1，增益为 1/2.1。
    check((filter->angularVelocity(sample) - core::Vec3d(0, .1, 0)).norm()
              < 1e-12,
          "gyro saturation threshold or bias gain");
    filter->predict(sample, .01);
    check((filter->velocity() - core::Vec3d(.002, 0, 0)).norm() < 1e-12,
          "acceleration saturation or gravity fallback");
  }
}  // namespace

int main() {
  try {
    auto input = pointlio::makeInputFilter();
    auto output = pointlio::makeOutputFilter({});
    for (auto* filter : {input.get(), output.get()}) {
      checkLidar(*filter);
      checkPrediction(*filter);
    }
    checkDensePropagation(*input, false);
    checkDensePropagation(*output, true);
    checkSaturation();
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
