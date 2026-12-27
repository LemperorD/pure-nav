#include <array>
#include <cmath>
#include <iostream>

#include "use-ikfom.hpp"

namespace {
  using Filter = esekfom::esekf<state_ikfom, 12, input_ikfom>;
  int matches = 1;

  // 用重复的平面约束分别触发观测空间和状态空间的求解分支。
  void observe(state_ikfom& state,
               esekfom::dyn_share_datastruct<double>& data) {
    data.h_x.setZero(matches, 12);
    data.h_x.col(0).setOnes();
    data.h.setConstant(matches, 1.0 - state.pos.x());
  }
  // 只保留绕机体系 X 轴的初始误差方差。绕 Z 轴转过半弧度后，
  // 这部分不确定性应通过右扰动的逆旋转投影到新的 Y 轴。
  bool checkRotationCovariance() {
    Filter::cov covariance = Filter::cov::Zero();
    covariance(3, 3) = 1;
    Filter filter(state_ikfom{}, covariance);
    std::array<double, state_ikfom::DOF> limits{};
    filter.init_dyn_share(get_f, df_dx, df_dw, observe, 4, limits.data());
    input_ikfom input;
    input.gyro.z() = 1;
    double dt = 0.5;
    Filter::processnoisecovariance noise =
        Filter::processnoisecovariance::Zero();
    filter.predict(dt, noise, input);
    const double expected = std::sin(dt) * std::sin(dt);
    const double measured = filter.get_P()(4, 4);
    std::cout << "姿态误差的 Y 轴方差 " << measured << "，期望 " << expected
              << '\n';
    return std::abs(measured - expected) < 1e-10;
  }

  // 在非零扰动处用中心差分检查球面雅可比，避免只覆盖零点近似。
  bool checkGravityJacobian() {
    S2 gravity;
    const Eigen::Vector2d delta(0.2, -0.1);
    Eigen::Matrix<double, 3, 2> analytic;
    Eigen::Matrix<double, 3, 2> numeric;
    gravity.S2_Mx(analytic, delta);
    constexpr double kStep = 1e-6;
    for (int axis = 0; axis < 2; ++axis) {
      auto plus = gravity;
      auto minus = gravity;
      auto upper = delta;
      auto lower = delta;
      upper[axis] += kStep;
      lower[axis] -= kStep;
      plus.boxplus(upper);
      minus.boxplus(lower);
      numeric.col(axis) = (plus.vec - minus.vec) / (2 * kStep);
    }
    const double error = (numeric - analytic).norm();
    std::cout << "重力雅可比差值范数 " << error << '\n';
    return error < 1e-7;
  }
}  // namespace

int main() {
  const bool rotation_ok = checkRotationCovariance();
  const bool gravity_ok = checkGravityJacobian();
  if (!rotation_ok || !gravity_ok) {
    return 3;
  }
  static_assert(state_ikfom::DOF == 23 && state_ikfom::DIM == 24);
  std::array<double, state_ikfom::DOF> limits;
  limits.fill(1e-6);
  for (int count : {1, 32}) {
    matches = count;
    Filter filter;
    filter.init_dyn_share(get_f, df_dx, df_dw, observe, 4, limits.data());

    // 静止时比力与重力相抵，传播不应产生速度或位移。
    input_ikfom input;
    input.acc = -filter.get_x().grav.vec;
    double dt = 0.01;
    auto noise = process_noise_cov();
    filter.predict(dt, noise, input);
    if (!filter.get_x().vel.isZero() || !filter.get_x().pos.isZero()) {
      return 1;
    }

    // 独立同方差观测的等效方差为单次方差除以匹配数。
    constexpr double kVariance = 0.1;
    const double prior = filter.get_P()(0, 0);
    const double expected = prior / (prior + kVariance / count);
    double elapsed = 0;
    filter.update_iterated_dyn_share_modified(kVariance, elapsed);
    if (!filter.get_P().allFinite() || !std::isfinite(filter.get_x().pos.x())
        || std::abs(filter.get_x().pos.x() - expected) > 1e-8
        || std::abs(filter.get_P()(0, 0) - prior * (1.0 - expected)) > 1e-8) {
      return 2;
    }
  }
  return 0;
}
