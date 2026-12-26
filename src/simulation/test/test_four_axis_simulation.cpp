#include <unistd.h>

#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "geometry/vehicle_frame_state.hpp"
#include "simulation/backends/gazebo_sim/gazebo_sim.hpp"
#include "simulation/bridge/sim_mcu.hpp"
#include "test_check.hpp"

namespace {
  using namespace pure;
  constexpr double kPi = 3.14159265358979323846;

  std::string readFile(const std::filesystem::path& path) {
    std::ifstream stream(path);
    std::stringstream buffer;
    buffer << stream.rdbuf();
    return buffer.str();
  }

  std::string extractModel(const std::string& source) {
    const auto begin = source.find("<model ");
    const auto end = source.find("</model>");
    if (begin == std::string::npos || end == std::string::npos) {
      throw std::runtime_error("fixture model not found");
    }
    return source.substr(begin, end - begin + 8);
  }

  common::VehicleCalibration fixtureCalibration() {
    common::VehicleCalibration calibration;
    calibration.yaw_big.parent_from_axis.translation() = Eigen::Vector3d(
        0.0, 0.0, 0.1376);
    calibration.roll.parent_from_axis.translation() = Eigen::Vector3d(0.0, 0.0,
                                                                      0.02);
    calibration.roll.axis = Eigen::Vector3d::UnitX();
    calibration.yaw_small.parent_from_axis.translation() = Eigen::Vector3d(
        0.01, 0.0, 0.03);
    calibration.pitch.parent_from_axis.translation() = Eigen::Vector3d(0.0, 0.0,
                                                                       0.16);
    calibration.pitch.axis = Eigen::Vector3d::UnitY();
    calibration.pitch_from_camera.translation() = Eigen::Vector3d(0.1, 0.0,
                                                                  0.045);
    calibration.gimbal_mount.parent = "gimbal_big_yaw";
    return calibration;
  }

  void check() {
    const std::filesystem::path dir = std::filesystem::temp_directory_path()
                                    / ("pure-nav-four-axis-"
                                       + std::to_string(::getpid()));
    std::filesystem::create_directories(dir);
    const auto fixture = readFile(PURE_NAV_FOUR_AXIS_SDF);
    const auto model = extractModel(fixture);
    const auto world_path = dir / "four_axis.sdf";
    std::ofstream(world_path)
        << "<sdf version='1.9'><world name='four_axis_test'>"
           "<gravity>0 0 0</gravity>"
           "<plugin filename='gz-sim-physics-system' "
           "name='gz::sim::systems::Physics'/>"
           "<plugin filename='gz-sim-user-commands-system' "
           "name='gz::sim::systems::UserCommands'/>"
           "<plugin filename='gz-sim-scene-broadcaster-system' "
           "name='gz::sim::systems::SceneBroadcaster'/>"
           "<plugin filename='gz-sim-imu-system' "
           "name='gz::sim::systems::Imu'/>"
           "<physics name='default' type='ignored'>"
           "<max_step_size>0.001</max_step_size>"
           "<real_time_factor>1</real_time_factor></physics>"
        << model
        << "<model name='floor'><static>true</static><link name='body'>"
           "<collision name='plane'><geometry><plane>"
           "<normal>0 0 1</normal><size>8 8</size>"
           "</plane></geometry></collision></link></model>"
           "</world></sdf>";
    const auto config_path = dir / "simulation.yaml";
    std::ofstream(config_path)
        << "version: 1\nbackend: gazebosim\nworld: four_axis.sdf\n"
           "model: sentry_four_axis\nstep_size_s: 0.001\n"
           "base_height_m: 0.076\nchassis_link: chassis\n"
           "render_sensors: false\n";
    auto factory = simulation::makeFactory(config_path);
    auto product = factory->createTypedProduct();
    auto& gz = dynamic_cast<simulation::GazeboSim&>(*product);
    gz.init();
    gz.start();
    for (int i = 0; i < 100; ++i) {
      gz.step();
    }
    gz.setFourAxisGimbal(0.5, 0.25, -0.35, 0.2);
    for (int i = 0; i < 2500; ++i) {
      gz.step();
    }
    const auto initial = gz.controlState();
    CHECK(initial.has_roll && initial.has_small_yaw);
    CHECK_NEAR(initial.gimbal_yaw_rad, 0.5, 0.05);
    CHECK_NEAR(initial.gimbal_roll_rad, 0.25, 0.05);
    CHECK_NEAR(initial.gimbal_small_yaw_rad, -0.35, 0.05);
    CHECK_NEAR(initial.gimbal_pitch_rad, 0.2, 0.05);

    simulation::SimMcuConfig mcu_config;
    mcu_config.four_axis = true;
    mcu_config.feedback_rate_hz = 500.0;
    simulation::SimMcu mcu(mcu_config);
    driver::SentryFrameParser parser;
    driver::SentryFrameCalibration frame_cal{};
    common::VehicleFrameState frames(fixtureCalibration());
    const auto& calibration = frames.calibration();
    CHECK(calibration.yaw_small.axis.isApprox(Eigen::Vector3d::UnitZ()));
    std::uint64_t sequence = 0;
    bool have_snapshot = false;
    common::FrameSnapshot snapshot;
    std::int64_t last_stamp = 0;
    for (int step = 0; step < 120; ++step) {
      gz.step();
      const auto state = gz.controlState();
      const auto imu = gz.imuSamples("chassis_imu");
      simulation::JointReadback joints;
      joints.yaw_big = {state.gimbal_yaw_rad, state.gimbal_yaw_vel_rps};
      joints.roll = {state.gimbal_roll_rad, state.gimbal_roll_vel_rps};
      joints.yaw_small = {state.gimbal_small_yaw_rad,
                          state.gimbal_small_yaw_vel_rps};
      joints.pitch = {state.gimbal_pitch_rad, state.gimbal_pitch_vel_rps};
      simulation::ImuReadback imu_readback;
      imu_readback.orientation = state.chassis_imu_orientation;
      imu_readback.angular_velocity = imu.empty() ? core::Vec3d::Zero()
                                                  : imu.back().angular_velocity;
      mcu.observe(joints, imu_readback, step * 1000000LL);
      while (const auto message = mcu.nextUplink()) {
        std::vector<driver::SentryReceivePacket> packets;
        parser.feed(*message, packets);
        CHECK(packets.size() == 1u);
        if (packets.empty()) {
          continue;
        }
        driver::ReceiveMeta meta;
        meta.receive_ns = static_cast<std::int64_t>(message->timestampNs);
        meta.transport_delay_ns = static_cast<std::int64_t>(
                                      message->timestampNs)
                                - mcu.lastUplinkSampleNs();
        meta.uncertainty_ns = 5000000;
        meta.session = 1;
        meta.sequence = ++sequence;
        const auto feedback = driver::decodeFeedback(packets.front(), meta,
                                                     frame_cal);
        CHECK(feedback.has_value());
        if (!feedback) {
          continue;
        }
        CHECK(feedback->bigYawValid() && feedback->rollValid()
              && feedback->smallYawValid() && feedback->pitchValid());
        CHECK(std::abs(feedback->yaw_big.position_rad - state.gimbal_yaw_rad)
              < 0.05);
        CHECK(std::abs(feedback->roll.position_rad - state.gimbal_roll_rad)
              < 0.05);
        CHECK(std::abs(feedback->yaw_small.position_rad
                       - state.gimbal_small_yaw_rad)
              < 0.05);
        CHECK(std::abs(feedback->pitch.position_rad - state.gimbal_pitch_rad)
              < 0.05);
        const auto status = frames.ingest(*feedback);
        CHECK(status == common::PushStatus::kAccepted
              || status == common::PushStatus::kNewSession);
        const auto sampled = frames.sample(feedback->sample_ns, meta.session,
                                           common::MountKind::kGimbal);
        CHECK(sampled.has_value());
        if (sampled) {
          snapshot = *sampled;
          last_stamp = feedback->sample_ns;
          have_snapshot = true;
        }
      }
    }
    CHECK(have_snapshot);
    if (!have_snapshot) {
      std::filesystem::remove_all(dir);
      return;
    }
    CHECK(last_stamp > 0);
    // 将 Gazebo 真实 link 世界位姿转换为相对底盘变换，与反馈运动学快照比较。
    const auto final_state = gz.controlState();
    core::Pose3D chassis_pose;
    core::Pose3D yaw_pose, roll_pose, small_pose, pitch_pose, camera_pose;
    for (const auto& frame : final_state.frames) {
      if (frame.first == "chassis") {
        chassis_pose = frame.second;
      } else if (frame.first == "gimbal_yaw") {
        yaw_pose = frame.second;
      } else if (frame.first == "gimbal_roll") {
        roll_pose = frame.second;
      } else if (frame.first == "gimbal_small_yaw") {
        small_pose = frame.second;
      } else if (frame.first == "gimbal_pitch") {
        pitch_pose = frame.second;
      } else if (frame.first == "camera") {
        camera_pose = frame.second;
      }
    }
    auto relative = [&](const core::Pose3D& target) {
      const auto inv = chassis_pose.orientation.conjugate();
      const auto p = inv * (target.position - chassis_pose.position);
      const auto q = inv * target.orientation;
      return Eigen::Isometry3d(Eigen::Translation3d(p) * q.normalized());
    };
    auto close = [](const Eigen::Isometry3d& a, const Eigen::Isometry3d& b,
                    double tolerance) {
      return (a.matrix() - b.matrix()).cwiseAbs().maxCoeff() < tolerance;
    };
    // 最新快照对应采样时刻在最后一帧附近，关节已稳定，允许较小时间差。
    CHECK(close(snapshot.base_from_big_yaw, relative(yaw_pose), 0.02));
    CHECK(close(snapshot.base_from_roll, relative(roll_pose), 0.02));
    CHECK(close(snapshot.base_from_small_yaw, relative(small_pose), 0.02));
    CHECK(close(snapshot.base_from_pitch, relative(pitch_pose), 0.02));
    CHECK(close(snapshot.base_from_camera, relative(camera_pose), 0.02));
    CHECK(snapshot.relative_angular_velocity.allFinite());
    CHECK(snapshot.relative_linear_velocity.allFinite());

    gz.stop();
    std::filesystem::remove_all(dir);
  }
}  // namespace

int main() {
  pure_nav_test::run("Gazebo four-axis feedback closed loop", check);
  return pure_nav_test::summary();
}
