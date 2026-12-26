#include <unistd.h>

#include <cmath>
#include <fstream>
#include <limits>
#include <stdexcept>

#include "geometry/vehicle_frame_state.hpp"
#include "nav_common/runtime/navigation_runtime.hpp"
#include "nav_common/runtime/vehicle_adapter.hpp"
#include "test_check.hpp"

namespace {
  using namespace pure;
  using common::McuFeedback;
  using common::VehicleCalibration;
  using common::VehicleFrameState;

  constexpr double kPi = 3.14159265358979323846;

  template <class F>
  void rejects(F&& f) {
    bool rejected = false;
    try {
      f();
    } catch (const std::exception&) {
      rejected = true;
    }
    CHECK(rejected);
  }

  McuFeedback feedbackAt(std::int64_t stamp_ns, double yaw = 0.0,
                         double yaw_rate = 0.0, std::uint64_t session = 1) {
    McuFeedback feedback = common::makeNeutralFeedback();
    feedback.sample_ns = stamp_ns;
    feedback.receive_ns = stamp_ns;
    feedback.uncertainty_ns = 0;
    feedback.session = session;
    feedback.sequence = static_cast<std::uint64_t>(stamp_ns / 2000000 + 1);
    feedback.yaw_big = {yaw, yaw_rate};
    feedback.mark = static_cast<std::uint8_t>(feedback.sequence);
    return feedback;
  }

  VehicleCalibration standardCalibration() {
    VehicleCalibration calibration;
    calibration.monitor_only = false;
    calibration.uncertainty_ns = 0;
    calibration.gimbal_mount.parent = "gimbal_big_yaw";
    calibration.gimbal_mount.parent_from_imu.translation() = Eigen::Vector3d(
        0.15, 0.02, 0.1);
    calibration.history.max_age_ns = 30000000;
    calibration.history.max_gap_ns = 20000000;
    calibration.history.max_wait_ns = 0;
    return calibration;
  }

  std::string minimalVehicleYaml(const std::string& extra_root = {},
                                 const std::string& overwrite = {}) {
    std::string text = R"(version: 1
monitor_only: true
history:
  duration_ms: 2000
  max_gap_ms: 20
  max_age_ms: 30
  max_wait_ms: 10
axes:
  yaw_big: {sign: 1, zero_rad: 0.0, axis: [0, 0, 1]}
  roll: {sign: 1, zero_rad: 0.0, axis: [1, 0, 0]}
  yaw_small: {sign: 1, zero_rad: 0.0, axis: [0, 0, 1]}
  pitch: {sign: 1, zero_rad: 0.0, axis: [0, 1, 0]}
joints:
  yaw_big:
    parent_from_axis: {position_m: [0, 0, 0], orientation_xyzw: [0, 0, 0, 1]}
    rotor_from_child: {position_m: [0, 0, 0], orientation_xyzw: [0, 0, 0, 1]}
  roll:
    parent_from_axis: {position_m: [0, 0, 0], orientation_xyzw: [0, 0, 0, 1]}
    rotor_from_child: {position_m: [0, 0, 0], orientation_xyzw: [0, 0, 0, 1]}
  yaw_small:
    parent_from_axis: {position_m: [0, 0, 0], orientation_xyzw: [0, 0, 0, 1]}
    rotor_from_child: {position_m: [0, 0, 0], orientation_xyzw: [0, 0, 0, 1]}
  pitch:
    parent_from_axis: {position_m: [0, 0, 0], orientation_xyzw: [0, 0, 0, 1]}
    rotor_from_child: {position_m: [0, 0, 0], orientation_xyzw: [0, 0, 0, 1]}
mounts:
  chassis: {parent: chassis, xyz_m: [0, 0, 0], wxyz: [1, 0, 0, 0]}
  gimbal: {parent: gimbal_big_yaw, xyz_m: [0, 0, 0], wxyz: [1, 0, 0, 0]}
extrinsics:
  imu_from_lidar: {position_m: [0, 0, 0], orientation_xyzw: [0, 0, 0, 1]}
  pitch_from_camera: {position_m: [0, 0, 0], orientation_xyzw: [0, 0, 0, 1]}
  camera_from_optical: {position_m: [0, 0, 0], orientation_xyzw: [0, 0, 0, 1]}
  base_from_chassis_imu: {position_m: [0, 0, 0], orientation_xyzw: [0, 0, 0, 1]}
)";
    if (!extra_root.empty()) {
      text += extra_root + "\n";
    }
    if (!overwrite.empty()) {
      text = overwrite;
    }
    return text;
  }

  void testCounterExampleGimbalHold() {
    VehicleCalibration calibration = standardCalibration();
    auto state = std::make_shared<VehicleFrameState>(calibration);
    state->ingest(feedbackAt(1000000, 0.0, -2.0, 1));
    app::VehicleAdapter streaming(state);
    const auto tracking = streaming.trackingFromBase(1000000,
                                                     app::LidarMount::kGimbal);
    CHECK(tracking.stamp_ns == 1000000);
    CHECK(tracking.valid_until_ns >= 1000000);
    CHECK(tracking.pose.position.allFinite());
    CHECK(tracking.angular_velocity.allFinite());

    core::NavigationState imu;
    imu.header.stamp_ns = 1000000;
    imu.header.frame = core::Frame::kMap;
    imu.pose.position = Eigen::Vector3d(0.15, 0.02, 0.1);
    imu.pose.orientation = Eigen::Quaterniond::Identity();
    imu.state = core::LocalizationState::kTracking;
    imu.valid_until_ns = 1000000 + 50000000;
    // 云台世界稳向：IMU 世界角速度为 0，底盘以 +2 rad/s 自旋。
    CHECK(app::applyTrackingFromBase(imu, tracking));
    CHECK(imu.tracked_frame == core::Frame::kBase);
    CHECK(imu.pose.position.norm() < 1e-9);
    CHECK(imu.pose.orientation.angularDistance(Eigen::Quaterniond::Identity())
          < 1e-9);
    CHECK((imu.angular_velocity - Eigen::Vector3d(0, 0, 2.0)).norm() < 1e-6);
    CHECK(imu.linear_velocity.norm() < 1e-9);
  }

  void testApplyTrackingValidationAndFailure() {
    core::NavigationState state;
    state.header.stamp_ns = 1000;
    state.header.frame = core::Frame::kMap;
    state.pose.position = Eigen::Vector3d::Zero();
    state.pose.orientation = Eigen::Quaterniond::Identity();
    state.state = core::LocalizationState::kTracking;
    state.valid_until_ns = 5000;
    app::TrackingFromBase transform;
    transform.stamp_ns = 1000;
    transform.valid_until_ns = 4000;
    transform.pose.position = Eigen::Vector3d(1, 2, 0);
    transform.pose.orientation = Eigen::Quaterniond(
        Eigen::AngleAxisd(kPi / 2.0, Eigen::Vector3d::UnitZ()));
    transform.linear_velocity = Eigen::Vector3d(0, 3, 0);
    transform.angular_velocity = Eigen::Vector3d(0, 0, 2);
    state.angular_velocity = Eigen::Vector3d(0, 0, 1);
    CHECK(app::applyTrackingFromBase(state, transform));
    CHECK((state.pose.position - Eigen::Vector3d(1, 2, 0)).norm() < 1e-9);
    CHECK((state.linear_velocity - Eigen::Vector3d(-2, 4, 0)).norm() < 1e-9);
    CHECK(std::abs(state.angular_velocity.z() - 3.0) < 1e-9);
    CHECK(state.valid_until_ns == 4000);

    auto expectLost = [](const app::TrackingFromBase& bad) {
      core::NavigationState failed;
      failed.header.stamp_ns = 1000;
      failed.header.frame = core::Frame::kMap;
      failed.pose.orientation = Eigen::Quaterniond::Identity();
      failed.state = core::LocalizationState::kTracking;
      failed.valid_until_ns = 5000;
      CHECK(!app::applyTrackingFromBase(failed, bad));
      CHECK(failed.state == core::LocalizationState::kLost);
      CHECK(failed.valid_until_ns == failed.header.stamp_ns);
    };
    app::TrackingFromBase stale = transform;
    stale.stamp_ns = 999;
    expectLost(stale);
    app::TrackingFromBase expired = transform;
    expired.valid_until_ns = expired.stamp_ns - 1;
    expectLost(expired);
    app::TrackingFromBase nan_pose = transform;
    nan_pose.pose.position.x() = std::numeric_limits<double>::quiet_NaN();
    expectLost(nan_pose);
    app::TrackingFromBase bad_quat = transform;
    bad_quat.pose.orientation = Eigen::Quaterniond(2.0, 0, 0, 0);
    expectLost(bad_quat);
    app::TrackingFromBase bad_velocity = transform;
    bad_velocity.linear_velocity.x() = std::numeric_limits<double>::infinity();
    expectLost(bad_velocity);
  }

  void testFillChassisCommandSafety() {
    VehicleCalibration calibration = standardCalibration();
    calibration.command_profile = "si_cloud";
    auto frames = std::make_shared<VehicleFrameState>(calibration);
    app::VehicleAdapter adapter(frames, calibration);

    core::ChassisCommand command;
    command.status = core::DataStatus::kValid;
    command.header.frame = core::Frame::kBase;
    command.header.stamp_ns = 1000000;
    command.valid_until_ns = 100000000;
    command.linear_velocity = Eigen::Vector3d(0.5, 0.2, 0.0);
    command.yaw_rate_rps = 1.0;

    driver::SentrySendPacket packet{};
    packet.displacement_target_velocity_x = 9.0f;
    CHECK(!adapter.fillChassisCommand(command, 1000000, packet));
    CHECK(packet.displacement_target_velocity_x == 0.0f);
    CHECK(packet.displacement_target_velocity_y == 0.0f);
    CHECK(packet.displacement_target_velocity_yaw == 0.0f);

    frames->ingest(feedbackAt(1000000, 0.5, 2.0, 1));
    // 输入 yaw_big.velocity=2 rad/s 已在 sample 处同步。
    CHECK(adapter.fillChassisCommand(command, 1000000, packet));
    const double theta = 0.5;
    CHECK_NEAR(static_cast<double>(packet.displacement_target_velocity_x),
               0.5 * std::cos(theta) + 0.2 * std::sin(theta), 1e-5);
    CHECK_NEAR(static_cast<double>(packet.displacement_target_velocity_y),
               -0.5 * std::sin(theta) + 0.2 * std::cos(theta), 1e-5);
    CHECK_NEAR(static_cast<double>(packet.displacement_target_velocity_yaw),
               1.0, 1e-5);

    // 10 ms 年龄: |2| * 0.01 = 0.02 <= 0.03 仍允许。
    CHECK(adapter.fillChassisCommand(command, 1000000 + 10000000, packet));
    // 20 ms 年龄超过 0.03 rad 预算，必须清零拒绝。
    CHECK(!adapter.fillChassisCommand(command, 1000000 + 20000000, packet));
    CHECK(packet.displacement_target_velocity_x == 0.0f);
    CHECK(packet.displacement_target_velocity_yaw == 0.0f);
    // 超时 31 ms 同样拒绝。
    CHECK(!adapter.fillChassisCommand(command, 1000000 + 31000000, packet));

    // monitor_only 即使新鲜也拒绝发送。
    VehicleCalibration monitor = calibration;
    monitor.monitor_only = true;
    auto monitor_frames = std::make_shared<VehicleFrameState>(monitor);
    app::VehicleAdapter monitor_adapter(monitor_frames, monitor);
    monitor_frames->ingest(feedbackAt(1000000, 0.5, 0.0, 1));
    CHECK(!monitor_adapter.fillChassisCommand(command, 1000000, packet));
    CHECK(packet.displacement_target_velocity_yaw == 0.0f);

    // 时间不确定度也纳入角度误差预算。
    VehicleCalibration uncertain = calibration;
    uncertain.uncertainty_ns = 20000000;
    auto uncertain_frames = std::make_shared<VehicleFrameState>(uncertain);
    app::VehicleAdapter uncertain_adapter(uncertain_frames, uncertain);
    uncertain_frames->ingest(feedbackAt(1000000, 0.5, 2.0, 1));
    CHECK(!uncertain_adapter.fillChassisCommand(command, 1000000, packet));
  }

  void testVehicleCalibrationLoader() {
    const auto loaded = app::loadVehicleCalibration(
        PURE_NAV_VEHICLE_FRAMES_CONFIG);
    CHECK(loaded.monitor_only);
    CHECK(loaded.yaw_big.sign == 1.0);
    CHECK(loaded.history.duration_ns == 2000000000);
    CHECK(loaded.max_angle_error_rad > 0.0);

    const auto dir = std::filesystem::temp_directory_path()
                   / ("pure-nav-vehicle-yaml-" + std::to_string(::getpid()));
    std::filesystem::create_directories(dir);
    const auto file = dir / "vehicle_frames.yaml";
    auto write = [&](const std::string& content) {
      std::ofstream(file) << content;
    };
    write(minimalVehicleYaml());
    const auto minimal = app::loadVehicleCalibration(file);
    CHECK(minimal.monitor_only);

    write(minimalVehicleYaml("unknown_key: 1"));
    rejects([&] { app::loadVehicleCalibration(file); });

    write(minimalVehicleYaml().replace(
        minimalVehicleYaml().find("monitor_only: true"),
        std::string("monitor_only: true").size(), "monitor_only: false"));
    CHECK(!app::loadVehicleCalibration(file).monitor_only);

    auto invalid = minimalVehicleYaml();
    const std::string old_axis =
        "yaw_big: {sign: 1, zero_rad: 0.0, axis: [0, 0, 1]}";
    invalid.replace(invalid.find(old_axis), old_axis.size(),
                    "yaw_big: {sign: 0.5, zero_rad: 0.0, axis: [0, 0, 1]}");
    write(invalid);
    rejects([&] { app::loadVehicleCalibration(file); });

    write("version: 1\nmonitor_only: true\n");
    rejects([&] { app::loadVehicleCalibration(file); });
    std::filesystem::remove_all(dir);
  }

  void testMountCoordinatorStateMachine() {
    app::MountCoordinator coordinator;
    CHECK(coordinator.state() == app::MountSwitchState::kReady);
    CHECK(coordinator.activeMount() == app::LidarMount::kChassis);
    CHECK(!coordinator.request(app::LidarMount::kChassis, 1).accepted);
    auto result = coordinator.request(app::LidarMount::kGimbal, 11);
    CHECK(result.accepted && result.cancel_command);
    CHECK(coordinator.state() == app::MountSwitchState::kStopping);
    CHECK(!coordinator.request(app::LidarMount::kChassis, 12).accepted);

    // 运动中拒绝推进静止计时，不进入 Validating/Reinitializing。
    const std::int64_t t0 = 1000000000;
    result = coordinator.update(t0, 0.1, 0.0, true, true);
    CHECK(!result.accepted);
    CHECK(coordinator.state() == app::MountSwitchState::kStopping);
    result = coordinator.update(t0 + 1000000000, 0.0, 0.06, true, true);
    CHECK(!result.accepted);
    CHECK(coordinator.state() == app::MountSwitchState::kStopping);

    // 静止但不足 0.5 s。
    result = coordinator.update(t0 + 2000000000, 0.0, 0.0, true, true);
    CHECK(!result.accepted && !result.changed);
    result = coordinator.update(t0 + 2400000000, 0.01, 0.01, true, true);
    CHECK(!result.accepted && !result.changed);
    // 达到 0.5 s：递增 session 并重建历史，进入等待新定位。
    result = coordinator.update(t0 + 2500000000, 0.0, 0.0, true, false);
    CHECK(result.accepted && result.reset_history && !result.changed);
    CHECK(result.session == 1);
    CHECK(coordinator.state() == app::MountSwitchState::kWaitingForTracking);
    CHECK(coordinator.activeMount() == app::LidarMount::kGimbal);
    CHECK(coordinator.session() == 1);

    // 新定位有效后恢复 Ready。
    result = coordinator.update(t0 + 2600000000, 0.0, 0.0, true, true);
    CHECK(result.changed && result.accepted);
    CHECK(coordinator.state() == app::MountSwitchState::kReady);

    // 再次切回 chassis，测试标定不匹配进入 Failed 并可显式恢复。
    CHECK(coordinator.request(app::LidarMount::kChassis, 21).accepted);
    result = coordinator.update(t0 + 3000000000, 0.0, 0.0, false, true);
    CHECK(coordinator.state() == app::MountSwitchState::kStopping);
    CHECK(!result.accepted);
    result = coordinator.update(t0 + 3500000000, 0.0, 0.0, false, true);
    CHECK(!result.accepted);
    CHECK(coordinator.state() == app::MountSwitchState::kFailed);
    // Failed 状态必须显式重新请求。
    result = coordinator.request(app::LidarMount::kChassis, 22);
    CHECK(result.accepted);
    CHECK(coordinator.state() == app::MountSwitchState::kStopping);

    // 等待新定位超时进入 Failed。
    result = coordinator.update(t0 + 4000000000, 0.0, 0.0, true, false);
    CHECK(!result.reset_history);
    result = coordinator.update(t0 + 4500000000, 0.0, 0.0, true, false);
    CHECK(result.reset_history && result.session == 2);
    CHECK(coordinator.state() == app::MountSwitchState::kWaitingForTracking);
    result = coordinator.update(t0 + 6000000000, 0.0, 0.0, true, false);
    CHECK(coordinator.state() == app::MountSwitchState::kFailed);
    CHECK(!result.accepted);
  }

  void testNavigationConfigFrames() {
    const auto dir = std::filesystem::temp_directory_path()
                   / ("pure-nav-nav-frames-" + std::to_string(::getpid()));
    std::filesystem::create_directories(dir);
    const auto vehicle = dir / "vehicle_frames.yaml";
    std::ofstream(vehicle) << minimalVehicleYaml();
    const auto nav = dir / "navigation.yaml";
    const std::string base =
        "version: 1\nmode: mapping\nmotion: remote\n"
        "algorithms: {slam: superlio}\noutput_map: out.xyz\n";
    std::ofstream(nav) << base
                       << "frames: {lidar_mount: gimbal, vehicle_file: "
                          "vehicle_frames.yaml, source: sim_mcu}\n";
    auto config = app::loadNavigationConfig(nav);
    CHECK(config.explicit_mount);
    CHECK(config.lidar_mount == app::LidarMount::kGimbal);
    CHECK(config.frame_source == app::FrameSource::kSimMcu);
    CHECK(config.vehicle_file == vehicle);

    std::ofstream(nav) << base << "frames: {lidar_mount: chassis}\n";
    config = app::loadNavigationConfig(nav);
    CHECK(config.explicit_mount);
    CHECK(config.frame_source == app::FrameSource::kBackend);
    CHECK(config.vehicle_file.empty());

    std::ofstream(nav) << base
                       << "frames: {lidar_mount: chassis, source: sentry_v5}\n";
    rejects([&] { app::loadNavigationConfig(nav); });
    std::ofstream(nav) << base
                       << "frames: {lidar_mount: chassis, vehicle_file: "
                          "missing.yaml, source: backend}\n";
    rejects([&] { app::loadNavigationConfig(nav); });
    std::ofstream(nav) << base
                       << "frames: {lidar_mount: chassis, source: unknown}\n";
    rejects([&] { app::loadNavigationConfig(nav); });
    std::filesystem::remove_all(dir);
  }
}  // namespace

int main() {
  pure_nav_test::run("VehicleAdapter gimbal-hold counterexample",
                     testCounterExampleGimbalHold);
  pure_nav_test::run("applyTrackingFromBase validation",
                     testApplyTrackingValidationAndFailure);
  pure_nav_test::run("VehicleAdapter command safety",
                     testFillChassisCommandSafety);
  pure_nav_test::run("vehicle_frames YAML loader",
                     testVehicleCalibrationLoader);
  pure_nav_test::run("MountCoordinator state machine",
                     testMountCoordinatorStateMachine);
  pure_nav_test::run("navigation frames config compatibility",
                     testNavigationConfigFrames);
  return pure_nav_test::summary();
}
