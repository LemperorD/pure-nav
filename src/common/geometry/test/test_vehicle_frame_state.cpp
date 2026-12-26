#include <cmath>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>

#include "geometry/vehicle_frame_state.hpp"

namespace {
  using namespace pure::common;
  constexpr double kPi = 3.14159265358979323846;

  void check(bool value, const char* message) {
    if (!value) {
      throw std::runtime_error(message);
    }
  }

  bool near(double a, double b, double eps = 1e-9) {
    return std::abs(a - b) <= eps;
  }

  bool nearVec(const Eigen::Vector3d& a, const Eigen::Vector3d& b,
               double eps = 1e-9) {
    return (a - b).norm() <= eps;
  }

  bool nearIso(const Eigen::Isometry3d& a, const Eigen::Isometry3d& b,
               double eps = 1e-9) {
    return (a.matrix() - b.matrix()).cwiseAbs().maxCoeff() <= eps;
  }

  Eigen::Isometry3d pose(double x, double y, double z, double rx, double ry,
                         double rz) {
    Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
    transform.translation() = Eigen::Vector3d(x, y, z);
    transform.linear() = (Eigen::AngleAxisd(rz, Eigen::Vector3d::UnitZ())
                          * Eigen::AngleAxisd(ry, Eigen::Vector3d::UnitY())
                          * Eigen::AngleAxisd(rx, Eigen::Vector3d::UnitX()))
                             .toRotationMatrix();
    return transform;
  }

  Eigen::Isometry3d rotZ(double angle) {
    Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
    transform.linear() =
        Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    return transform;
  }

  McuFeedback feedbackAt(std::int64_t sample_ns, double yaw,
                         double yaw_dot = 0.0, std::uint64_t session = 1) {
    McuFeedback feedback;
    feedback.sample_ns = sample_ns;
    feedback.receive_ns = sample_ns + 1000;
    feedback.uncertainty_ns = 5000000;
    feedback.session = session;
    feedback.sequence = static_cast<std::uint64_t>(sample_ns / 2000000);
    feedback.yaw_big = {yaw, yaw_dot};
    feedback.roll = {0.0, 0.0};
    feedback.yaw_small = {0.0, 0.0};
    feedback.pitch = {0.0, 0.0};
    feedback.chassis_orientation = Eigen::Quaterniond::Identity();
    feedback.chassis_gyro = Eigen::Vector3d::Zero();
    feedback.valid_mask = kBigYawValid | kRollValid | kSmallYawValid
                        | kPitchValid | kChassisImuValid | kTimestampValid;
    return feedback;
  }

  VehicleCalibration simpleYawCalibration(const Eigen::Vector3d& axis_origin,
                                          const Eigen::Vector3d& lever) {
    VehicleCalibration calibration;
    calibration.yaw_big.parent_from_axis.translation() = axis_origin;
    calibration.gimbal_mount.parent = "gimbal_big_yaw";
    calibration.gimbal_mount.parent_from_imu.translation() = lever;
    calibration.history.max_gap_ns = 20000000;
    calibration.history.max_age_ns = 30000000;
    return calibration;
  }

  void testAnglesAndContinuousTurns() {
    VehicleCalibration calibration = simpleYawCalibration(
        Eigen::Vector3d::Zero(), Eigen::Vector3d(0.2, 0.05, 0.1));
    VehicleFrameState state(calibration);
    const double angles[] = {0.0, kPi / 2.0, -kPi / 2.0, kPi, -kPi};
    std::int64_t time = 1000000;
    for (const double angle : angles) {
      state.reset(1);
      state.ingest(feedbackAt(time, angle, 1.5));
      const auto snapshot = state.sample(time, 1, MountKind::kGimbal);
      check(snapshot.has_value(), "angle snapshot missing");
      const Eigen::Isometry3d expected = rotZ(angle)
                                       * pose(0.2, 0.05, 0.1, 0, 0, 0);
      check(nearIso(snapshot->base_from_imu, expected, 1e-12),
            "gimbal mount rotation mismatch");
      check(nearIso(snapshot->base_from_big_yaw, rotZ(angle), 1e-12),
            "big yaw transform mismatch");
      check(nearVec(snapshot->relative_angular_velocity,
                    Eigen::Vector3d(0, 0, -1.5), 1e-12),
            "gimbal yaw relative angular velocity sign/scale");
      check(nearVec(snapshot->relative_linear_velocity, Eigen::Vector3d::Zero(),
                    1e-12),
            "zero axis origin must not double compensate lever arm");
      time += 1000000;
    }

    // 大 Yaw 连续十圈：数值不卷绕，插值跨越 2pi 边界仍连续。
    VehicleFrameState turns(calibration);
    const std::int64_t t0 = 100000000;
    const double start = 10.0 * 2.0 * kPi - 0.05;
    turns.ingest(feedbackAt(t0, start, 2.0, 3));
    turns.ingest(feedbackAt(t0 + 10000000, start + 0.1, 2.0, 3));
    const auto interpolated = turns.sample(t0 + 5000000, 3);
    check(interpolated.has_value(), "10-turn interpolation missing");
    check(near(interpolated->feedback.yaw_big.position_rad, start + 0.05, 1e-9),
          "big yaw wrapped instead of staying continuous");
    const auto chain = interpolated->base_from_big_yaw.linear();
    check((chain - rotZ(start + 0.05).linear()).norm() < 1e-12,
          "transform does not follow continuous big yaw");
  }

  void testAxisOriginAndNonParallelInstallation() {
    VehicleCalibration calibration = simpleYawCalibration(
        Eigen::Vector3d(0.3, -0.2, 0.05), Eigen::Vector3d(0.1, 0.02, 0.04));
    VehicleFrameState state(calibration);
    const double theta = 0.7;
    const double theta_dot = -2.3;
    state.ingest(feedbackAt(1000000, theta, theta_dot, 2));
    const auto snapshot = state.sample(1000000, 2, MountKind::kGimbal);
    check(snapshot.has_value(), "axis origin snapshot missing");
    const Eigen::Vector3d expected =
        rotZ(-theta).linear()
        * (Eigen::Vector3d(0, 0, 1).cross(Eigen::Vector3d(0.3, -0.2, 0.05))
           * theta_dot);
    check(nearVec(snapshot->relative_linear_velocity, expected, 1e-12),
          "nonzero axis origin lever-arm velocity mismatch");

    // 四轴非平行安装链：验证相机与 IMU 变换组合。
    VehicleCalibration four;
    four.yaw_big.parent_from_axis = pose(0, 0, 0.16, 0, 0, 0);
    four.roll.parent_from_axis = pose(0.01, 0, 0.02, 0, 0, 0);
    four.yaw_small.parent_from_axis = pose(0, 0.01, 0.03, 0, 0, 0);
    four.pitch.parent_from_axis = pose(0.02, 0, 0.04, 0, 0, 0);
    four.gimbal_mount.parent = "gimbal_pitch";
    four.gimbal_mount.parent_from_imu = pose(0.05, -0.02, 0.03, 0.1, -0.2, 0.3);
    four.imu_from_lidar = pose(-0.011, -0.02329, 0.04412, 0, 0, 0);
    four.pitch_from_camera = pose(0.1, 0, 0.045, 0, 0, 0);
    four.camera_from_optical = pose(0, 0, 0, -kPi / 2.0, 0, -kPi / 2.0);
    VehicleFrameState four_state(four);
    McuFeedback fb = feedbackAt(2000000, 0.4, 0.1, 4);
    fb.roll = {0.2, -0.3};
    fb.yaw_small = {-0.1, 0.4};
    fb.pitch = {0.15, 0.2};
    four_state.ingest(fb);
    const auto snap = four_state.sample(2000000, 4, MountKind::kGimbal);
    check(snap.has_value(), "four-axis snapshot missing");
    const Eigen::Isometry3d expected_imu = snap->base_from_pitch
                                         * four.pitch_from_camera
                                         * four.camera_from_optical;
    check(nearIso(snap->base_from_optical, expected_imu, 1e-12),
          "optical chain mismatch");
    check(nearIso(snap->base_from_lidar,
                  snap->base_from_imu * four.imu_from_lidar, 1e-12),
          "lidar extrinsic composition mismatch");
    // 非平行轴产生三维相对角速度，不再局限于 z 轴。
    check(snap->relative_angular_velocity.head<2>().norm() > 1e-4,
          "nonparallel axes must produce non-z angular velocity");

    // 坡面安装：父系带 roll/pitch 时相对量仍在 IMU 系表达。
    VehicleCalibration slope = calibration;
    slope.chassis_mount.parent_from_imu = pose(0, 0, 0.2, 0.2, -0.15, 0);
    VehicleFrameState slope_state(slope);
    slope_state.ingest(feedbackAt(3000000, -0.3, 1.2, 5));
    const auto chassis = slope_state.sample(3000000, 5, MountKind::kChassis);
    check(chassis.has_value(), "slope chassis snapshot missing");
    check(nearVec(chassis->relative_angular_velocity, Eigen::Vector3d::Zero(),
                  1e-12),
          "chassis mount must have zero relative angular velocity");
    check(nearVec(chassis->relative_linear_velocity, Eigen::Vector3d::Zero(),
                  1e-12),
          "chassis mount must have zero relative linear velocity");
    check(chassis->base_from_imu.translation().z() > 0.15,
          "slope mount translation missing");
  }

  void testHistorySemantics() {
    HistoryOptions options;
    options.duration_ns = 1000000000;
    options.max_gap_ns = 10000000;
    options.max_age_ns = 30000000;
    McuFeedbackHistory history(options);
    auto fb = feedbackAt(100000000, 0.1, 0.2, 10);
    fb.mark = 1;
    check(history.push(fb) == PushStatus::kAccepted, "first push rejected");
    check(history.push(fb) == PushStatus::kRejectedTimeRegression,
          "duplicate time accepted");
    fb.sample_ns = 50000000;
    check(history.push(fb) == PushStatus::kRejectedTimeRegression,
          "time regression accepted");
    fb.sample_ns = 100000000;
    fb.session = 9;
    check(history.push(fb) == PushStatus::kRejectedSession,
          "session rollback accepted");
    fb.session = 10;
    fb.sample_ns = 120000000;
    fb.mark = 5;
    check(history.push(fb) == PushStatus::kAccepted, "ordered push rejected");
    fb.sample_ns = 130000000;
    fb.mark = 9;
    fb.yaw_big = {0.5, 0.8};
    check(history.push(fb) == PushStatus::kAccepted, "second push rejected");
    check(history.droppedFrames() == 6 && history.markGapEvents() == 2,
          "mark gap accounting mismatch");
    // 同会话新样本线性插值。
    const auto interpolated = history.at(125000000, 10);
    check(interpolated.has_value(), "valid interpolation missing");
    check(near(interpolated->yaw_big.position_rad, 0.3, 1e-9)
              && near(interpolated->yaw_big.velocity_radps, 0.5, 1e-9),
          "joint linear interpolation mismatch");
    // 间隔 20 ms 超过 max_gap 10 ms，禁止插值。
    fb.sample_ns = 150000000;
    fb.yaw_big = {0.9, 0.1};
    fb.mark = 12;
    history.push(fb);
    check(history.droppedFrames() == 8 && history.markGapEvents() == 3,
          "second mark gap accounting mismatch");
    const auto gap = history.at(140000000, 10);
    check(!gap.has_value(), "interpolation across gap accepted");
    // 新会话会清空旧历史。
    fb.session = 11;
    fb.sample_ns = 160000000;
    fb.mark = 0;
    fb.chassis_orientation = Eigen::Quaterniond(
        Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitZ()));
    fb.valid_mask = kBigYawValid | kRollValid | kSmallYawValid | kPitchValid
                  | kChassisImuValid | kTimestampValid;
    check(history.push(fb) == PushStatus::kNewSession,
          "session increase not detected");
    check(!history.at(150000000, 10).has_value(),
          "old session history survived");
    check(history.push(fb) == PushStatus::kRejectedInvalid
              || history.push(fb) == PushStatus::kRejectedTimeRegression,
          "invalid duplicate accepted");
    // 四元数正负等价 SLERP 不翻转姿态。
    const Eigen::Quaterniond q0(
        Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitZ()));
    const Eigen::Quaterniond q1(
        Eigen::AngleAxisd(0.8, Eigen::Vector3d::UnitZ()));
    McuFeedback a = feedbackAt(200000000, 0.0, 0.0, 12);
    a.chassis_orientation = q0;
    McuFeedback b = feedbackAt(210000000, 0.0, 0.0, 12);
    b.chassis_orientation = Eigen::Quaterniond(-q1.coeffs());
    b.valid_mask = a.valid_mask;
    McuFeedbackHistory quat(options);
    quat.push(a);
    quat.push(b);
    const auto mid = quat.at(205000000, 12);
    check(mid.has_value(), "quaternion interpolation missing");
    const Eigen::Quaterniond expected = q0.slerp(0.5, q1).normalized();
    check(expected.angularDistance(mid->chassis_orientation) < 1e-9,
          "same-hemisphere slerp mismatch");
    check(std::abs(mid->chassis_orientation.norm() - 1.0) < 1e-9,
          "interpolated quaternion not normalized");

    // 数值非法与必要编码器位缺失均拒绝。
    McuFeedback bad = feedbackAt(300000000, 0.0, 0.0, 13);
    bad.yaw_big.position_rad = std::numeric_limits<double>::quiet_NaN();
    check(quat.push(bad) == PushStatus::kRejectedInvalid,
          "NaN feedback accepted");
    bad = feedbackAt(300000000, 0.0, 0.0, 13);
    bad.valid_mask &= ~kPitchValid;
    check(quat.push(bad) == PushStatus::kRejectedInvalid,
          "missing encoder validity accepted");
  }

  void testTimeoutAndLeverArmZeroOrigin() {
    VehicleCalibration calibration = simpleYawCalibration(
        Eigen::Vector3d(0.1, 0.2, 0.0), Eigen::Vector3d(0.05, -0.03, 0.02));
    calibration.history.max_age_ns = 20000000;
    VehicleFrameState state(calibration);
    state.ingest(feedbackAt(100000000, 0.5, 1.0, 1));
    check(state.latest(100000000, MountKind::kGimbal).has_value(),
          "fresh feedback missing");
    check(state.latest(120000000, MountKind::kGimbal).has_value(),
          "age boundary rejected");
    check(!state.latest(120000001, MountKind::kGimbal).has_value(),
          "stale feedback accepted");
    check(state.historySize() == 1 && state.currentSession() == 1,
          "history metadata mismatch");
  }

  VehicleCalibration randomCalibration() {
    VehicleCalibration calibration;
    calibration.yaw_big.parent_from_axis = pose(0.3, -0.2, 0.16, 0.1, -0.2,
                                                0.3);
    calibration.roll.parent_from_axis = pose(-0.05, 0.04, 0.02, 0.2, 0.1, -0.3);
    calibration.yaw_small.parent_from_axis = pose(0.02, 0.03, -0.01, -0.1, 0.3,
                                                  0.2);
    calibration.pitch.parent_from_axis = pose(0.04, -0.02, 0.05, 0.3, -0.1,
                                              0.1);
    calibration.gimbal_mount.parent = "gimbal_pitch";
    calibration.gimbal_mount.parent_from_imu = pose(0.08, -0.04, 0.06, 0.2,
                                                    -0.15, 0.25);
    calibration.imu_from_lidar = pose(-0.011, -0.02329, 0.04412, 0, 0, 0);
    calibration.history.max_gap_ns = 20000000;
    return calibration;
  }

  void testRandomFiniteDifference() {
    const VehicleCalibration calibration = randomCalibration();
    std::mt19937 rng(20261226u);
    std::uniform_real_distribution<double> angle(-3.0 * kPi, 3.0 * kPi);
    std::uniform_real_distribution<double> rate(-4.0, 4.0);
    constexpr double h = 1e-5;
    const std::int64_t base_ns = 10000000000LL;
    double max_linear_error = 0.0;
    double max_angular_error = 0.0;
    for (int trial = 0; trial < 1000; ++trial) {
      double q[4], qd[4];
      for (int axis = 0; axis < 4; ++axis) {
        q[axis] = angle(rng);
        qd[axis] = rate(rng);
      }
      auto make = [&](double delta_s) {
        McuFeedback fb = feedbackAt(
            base_ns + static_cast<std::int64_t>(delta_s * 1e9), 0, 0, 1);
        fb.yaw_big = {q[0] + delta_s * qd[0], qd[0]};
        fb.roll = {q[1] + delta_s * qd[1], qd[1]};
        fb.yaw_small = {q[2] + delta_s * qd[2], qd[2]};
        fb.pitch = {q[3] + delta_s * qd[3], qd[3]};
        fb.valid_mask = kBigYawValid | kRollValid | kSmallYawValid
                      | kPitchValid;
        return fb;
      };
      const auto minus = make(-h);
      const auto center = make(0.0);
      const auto plus = make(h);
      // 用同一状态按严格递增时间写入，然后查询中心精确样本。
      VehicleFrameState scan(calibration);
      scan.ingest(minus);
      scan.ingest(center);
      scan.ingest(plus);
      const auto mid = scan.sample(base_ns, 1, MountKind::kGimbal);
      check(mid.has_value(), "random snapshot missing");
      // 数值中心差分使用精确 t +/- h 的重建快照。
      VehicleFrameState left_state(calibration);
      left_state.ingest(minus);
      const auto at_minus = left_state.sample(base_ns - 10000, 1,
                                              MountKind::kGimbal);
      VehicleFrameState right_state(calibration);
      right_state.ingest(plus);
      const auto at_plus = right_state.sample(base_ns + 10000, 1,
                                              MountKind::kGimbal);
      check(at_minus && at_plus, "finite difference endpoints missing");
      const Eigen::Isometry3d t_minus = at_minus->imu_from_base;
      const Eigen::Isometry3d t_plus = at_plus->imu_from_base;
      const Eigen::Vector3d numeric_linear =
          (t_plus.translation() - t_minus.translation()) / (2.0 * h);
      const double linear_error =
          (numeric_linear - mid->relative_linear_velocity).norm();
      max_linear_error = std::max(max_linear_error, linear_error);
      const Eigen::Matrix3d relative = t_plus.linear()
                                     * t_minus.linear().transpose();
      const Eigen::AngleAxisd axis_angle(relative);
      const Eigen::Vector3d numeric_angular = axis_angle.axis()
                                            * axis_angle.angle() / (2.0 * h);
      const double angular_error =
          (numeric_angular - mid->relative_angular_velocity).norm();
      max_angular_error = std::max(max_angular_error, angular_error);
      if (linear_error >= 1e-5 || angular_error >= 1e-5) {
        std::cerr << "trial " << trial << " linear_error=" << linear_error
                  << " angular_error=" << angular_error << '\n';
        throw std::runtime_error("numeric derivative mismatch");
      }
      // 插值后的关节链也需与直接重建一致。
      if (trial < 20) {
        const auto interp = scan.sample(base_ns + 5000, 1, MountKind::kGimbal);
        check(interp.has_value(), "interpolated random snapshot missing");
        check(std::abs(interp->feedback.yaw_big.position_rad
                       - (q[0] + 0.5 * h * qd[0]))
                  < 1e-9,
              "interpolated joint angle mismatch");
      }
    }
    std::cout << "1000 random finite-difference max errors: linear="
              << max_linear_error << " m/s angular=" << max_angular_error
              << " rad/s\n";
  }
}  // namespace

int main() {
  try {
    testAnglesAndContinuousTurns();
    testAxisOriginAndNonParallelInstallation();
    testHistorySemantics();
    testTimeoutAndLeverArmZeroOrigin();
    testRandomFiniteDifference();
  } catch (const std::exception& error) {
    std::cerr << "vehicle frame state failed: " << error.what() << '\n';
    return 1;
  }
  std::cout << "vehicle frame state tests passed\n";
  return 0;
}
