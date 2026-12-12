#include <Eigen/Cholesky>
#include <cmath>
#include <limits>

#include "slam/Point-LIO-new/filter.hpp"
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
    checkSaturation();
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
