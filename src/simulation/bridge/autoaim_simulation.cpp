#include "autoaim_simulation.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <iostream>
#include <random>
#include <stdexcept>
#include <vector>

#include "autoaim_common/detector.hpp"
#include "autoaim_common/solver.hpp"
#include "autoaim_common/tracker.hpp"
#include "autoaim_snapshot.hpp"
#include "config/yaml.hpp"
#include "perception/terrain/dynamic_tracker.hpp"

namespace pure::simulation {
  AutoAimSimulationConfig loadAutoAimSimulationConfig(
      const std::filesystem::path& path) {
    namespace cfg = common::config;
    const auto root = cfg::load(path);
    cfg::keys(root,
              {"version", "target_offset_m", "lateral_amplitude_m",
               "vertical_amplitude_m", "period_s", "dropout_start_s",
               "dropout_duration_s", "target_width_m", "target_height_m",
               "lidar_assist", "lidar_noise_m", "lidar_delay_s"},
              "simulation_autoaim");
    cfg::version(root);
    AutoAimSimulationConfig c;
    const auto offset = root["target_offset_m"];
    if (!offset.IsSequence() || offset.size() != 3) {
      throw std::invalid_argument("target_offset_m needs XYZ");
    }
    for (int i = 0; i < 3; ++i) {
      c.target_offset_m[i] = offset[i].as<double>();
    }
    c.lateral_amplitude_m = cfg::number(root, "lateral_amplitude_m", true);
    c.vertical_amplitude_m = cfg::number(root, "vertical_amplitude_m", true);
    c.period_s = cfg::number(root, "period_s");
    c.dropout_start_s = cfg::number(root, "dropout_start_s", true);
    c.dropout_duration_s = cfg::number(root, "dropout_duration_s", true);
    c.target_width_m = cfg::number(root, "target_width_m");
    c.target_height_m = cfg::number(root, "target_height_m");
    if (root["lidar_assist"]) {
      c.lidar_assist = cfg::value<bool>(root, "lidar_assist");
    }
    if (root["lidar_noise_m"]) {
      c.lidar_noise_m = cfg::number(root, "lidar_noise_m", true);
    }
    if (root["lidar_delay_s"]) {
      c.lidar_delay_s = cfg::number(root, "lidar_delay_s", true);
    }
    if (!c.target_offset_m.allFinite() || c.target_offset_m.norm() > 100
        || c.target_offset_m.x() < .5 || c.lateral_amplitude_m < 0
        || c.lateral_amplitude_m > 10 || c.vertical_amplitude_m < 0
        || c.vertical_amplitude_m > 10 || c.period_s < 1 || c.period_s > 300
        || c.dropout_start_s < 0 || c.dropout_start_s > 86400
        || c.dropout_duration_s < 0 || c.dropout_duration_s > 86400
        || c.target_width_m <= 0 || c.target_width_m > 1
        || c.target_height_m <= 0 || c.target_height_m > 1
        || c.lidar_noise_m < 0 || c.lidar_noise_m > 1 || c.lidar_delay_s < 0
        || c.lidar_delay_s > 1) {
      throw std::invalid_argument(
          "invalid autoaim simulation target or timing");
    }
    return c;
  }

  struct AutoAimSimulation::Impl {
    AutoAimSimulationConfig config;
    GazeboSim& sim;
    std::filesystem::path snapshot;
    std::unique_ptr<core::IAutoAimProduct> detector, tracker, solver;
    core::AutoAimInput input;
    core::DetectionFrame detections;
    core::TargetPrediction prediction;
    core::AimSolution solution;
    core::Pose3D origin;
    core::Vec3d target{core::Vec3d::Zero()};
    perception::DynamicTracker lidar_tracker;
    std::deque<std::pair<core::Timestamp, std::vector<core::DynamicObstacle>>>
        lidar_history;
    std::mt19937 random{20261217U};
    core::RobotCapability lidar_robot;
    ui::AutoAimSimulationTruth truth_info;
    double start_time, last_publish{-1}, error{0};
    std::size_t valid{0};
    Impl(AutoAimSimulationConfig c, GazeboSim& s, std::filesystem::path p)
        : config(c),
          sim(s),
          snapshot(std::move(p)),
          origin(s.state().pose),
          start_time(s.state().time_s) {
      lidar_robot.configured = true;
      lidar_robot.length_m = .5;
      lidar_robot.width_m = .4;
      lidar_robot.height_m = .3;
      lidar_robot.safety_margin_m = .1;
      lidar_robot.max_speed_mps = .8;
      lidar_robot.max_yaw_rate_rps = 1.;
      lidar_robot.max_uphill_rad = .15;
      lidar_robot.max_downhill_rad = .15;
      lidar_robot.max_cross_slope_rad = .15;
      lidar_robot.max_step_up_m = .05;
      lidar_robot.max_drop_down_m = .05;
      detector = autoaim::makeDetectorFactoryFor("color_detector")
                     ->createTypedProduct();
      tracker = autoaim::makeTrackerFactoryFor("constant_velocity")
                    ->createTypedProduct();
      solver = autoaim::makeSolverFactoryFor("gimbal")->createTypedProduct();
      detector->init();
      tracker->init();
      solver->init();
      input.camera.calibrated = true;
      input.camera.intrinsics << 600, 0, 320, 0, 600, 180, 0, 0, 1;
      // optical x-right/y-down/z-forward -> gimbal x-forward/y-left/z-up.
      Eigen::Matrix3d rotation;
      rotation << 0, 0, 1, -1, 0, 0, 0, -1, 0;
      input.camera.camera_in_gimbal.orientation = core::Quaterniond(rotation);
      input.image.width = 640;
      input.image.height = 360;
      input.image.stride_bytes = 640 * 3;
      input.image.format = core::PixelFormat::kRgb8;
      input.image.pixels.resize(640 * 360 * 3);
    }
    void publish(double processing_ms, double detection_ms) {
      try {
        ui::writeAutoAimSnapshot(snapshot, input, detections, prediction,
                                 solution, processing_ms, detection_ms, true,
                                 sim.rendersSensors(),
                                 sim.rendersSensors() ? nullptr : &truth_info);
      } catch (const std::exception& e) {
        std::cerr << "simulation autoaim snapshot: " << e.what() << '\n';
      }
    }
  };
  AutoAimSimulation::AutoAimSimulation(AutoAimSimulationConfig config,
                                       GazeboSim& sim,
                                       std::filesystem::path snapshot)
      : impl_(std::make_unique<Impl>(config, sim, std::move(snapshot))) {
  }
  AutoAimSimulation::~AutoAimSimulation() = default;
  void AutoAimSimulation::update(const core::DataHeader& header) {
    auto& p = *impl_;
    const auto started = std::chrono::steady_clock::now();
    const auto truth = p.sim.state();
    const auto feedback = p.sim.controlState();
    const double t = truth.time_s - p.start_time;
    const double phase = 2 * std::acos(-1.) * t / p.config.period_s;
    core::Vec3d offset = p.config.target_offset_m;
    offset.y() += p.config.lateral_amplitude_m * std::sin(phase);
    offset.z() += p.config.vertical_amplitude_m * std::sin(phase * .7);
    p.target = p.origin.position + p.origin.orientation * offset;
    p.truth_info.target_position = p.target;
    p.truth_info.time_s = t;
    auto& input = p.input;
    input.lidar_obstacles.clear();
    // 渲染模式的目标是场景中的实体车，不能用虚拟目标真值伪造雷达航迹。
    if (p.config.lidar_assist && !p.sim.rendersSensors()) {
      core::TerrainInput lidar;
      lidar.state.header = header;
      lidar.state.header.frame = core::Frame::kMap;
      lidar.state.state = core::LocalizationState::kTracking;
      lidar.state.pose = truth.pose;
      lidar.state.valid_until_ns = header.stamp_ns + 300000000;
      lidar.robot = p.lidar_robot;
      lidar.registered_scan.header = lidar.state.header;
      lidar.registered_scan.complete = true;
      std::normal_distribution<double> noise(
          0., p.config.lidar_noise_m > 0 ? p.config.lidar_noise_m : 1.);
      const auto sample_noise = [&] {
        return p.config.lidar_noise_m > 0 ? noise(p.random) : 0.;
      };
      // 用 9 个世界系点模拟目标的一帧雷达回波；点的运动完全来自目标真值
      // 轨迹，后续身份、速度和预测时间轴由真实 DynamicTracker 生成。
      for (int ix = -1; ix <= 1; ++ix) {
        for (int iy = -1; iy <= 1; ++iy) {
          core::LidarPoint point;
          point.position = (p.target
                            + core::Vec3d(ix * .04 + sample_noise(),
                                          iy * .04 + sample_noise(),
                                          sample_noise()))
                               .cast<float>();
          point.intensity = 100.f;
          lidar.registered_scan.points.push_back(point);
        }
      }
      auto obstacles = p.lidar_tracker.update(lidar);
      p.lidar_history.emplace_back(header.stamp_ns, std::move(obstacles));
      const auto keep_since = header.stamp_ns - 2000000000LL;
      while (!p.lidar_history.empty()
             && p.lidar_history.front().first < keep_since) {
        p.lidar_history.pop_front();
      }
      const auto delayed = std::max<core::Timestamp>(
          0, header.stamp_ns
                 - static_cast<core::Timestamp>(p.config.lidar_delay_s * 1e9));
      for (const auto& entry : p.lidar_history) {
        if (entry.first <= delayed) {
          input.lidar_obstacles = entry.second;
        }
      }
    }
    input.image.header = header;
    input.image.header.frame = core::Frame::kCamera;
    input.observer.header = header;
    input.observer.base_pose = truth.pose;
    input.observer.status = core::DataStatus::kValid;
    input.observer.gimbal.header = header;
    input.observer.gimbal.header.frame = core::Frame::kBase;
    input.observer.gimbal.status = core::DataStatus::kValid;
    input.observer.gimbal.yaw = feedback.gimbal_yaw_rad;
    input.observer.gimbal.pitch = feedback.gimbal_pitch_rad;
    const core::Quaterniond gimbal_rotation =
        Eigen::AngleAxisd(feedback.gimbal_yaw_rad, core::Vec3d::UnitZ())
        * Eigen::AngleAxisd(feedback.gimbal_pitch_rad, core::Vec3d::UnitY());
    const core::Vec3d in_base = truth.pose.orientation.conjugate()
                              * (p.target - truth.pose.position);
    const core::Vec3d optical =
        input.camera.camera_in_gimbal.orientation.conjugate()
        * (gimbal_rotation.conjugate() * in_base);
    const bool optical_valid = optical.z() > .1;
    const double target_u = optical_valid
                              ? 320 + 600 * optical.x() / optical.z()
                              : 0.;
    const double target_v = optical_valid
                              ? 180 + 600 * optical.y() / optical.z()
                              : 0.;
    p.truth_info.target_image_point = {target_u, target_v};
    p.truth_info.target_image_valid = optical_valid && !p.sim.rendersSensors();
    std::fill(input.image.pixels.begin(), input.image.pixels.end(), 0);
    const bool dropout = p.config.dropout_duration_s > 0
                      && t >= p.config.dropout_start_s
                      && t < p.config.dropout_start_s
                                 + p.config.dropout_duration_s;
    if (!p.sim.rendersSensors() && optical_valid && !dropout) {
      const double u = target_u, v = target_v;
      const double w = 600 * p.config.target_width_m / optical.z(),
                   h = 600 * p.config.target_height_m / optical.z();
      // 目标未完整进入视野时不画半框，防止尺寸测距使用被裁切的宽高。
      if (u - w / 2 >= 0 && u + w / 2 < 640 && v - h / 2 >= 0
          && v + h / 2 < 360) {
        for (int y = std::ceil(v - h / 2); y < std::ceil(v + h / 2); ++y) {
          for (int x = std::ceil(u - w / 2); x < std::ceil(u + w / 2); ++x) {
            input.image.pixels[(y * 640 + x) * 3 + 2] = 255;
          }
        }
      }
    }
    if (p.sim.rendersSensors()) {
      // A missing rendered frame is unavailable input, never a virtual target
      // masquerading as a Gazebo camera image.
      const auto camera = p.sim.camera(header);
      if (!camera) {
        input.image = {};
        p.detections = {};
        p.prediction = {};
        p.solution = {};
        input.image.header = header;
        input.image.header.frame = core::Frame::kCamera;
        p.sim.setGimbal(feedback.gimbal_yaw_rad, feedback.gimbal_pitch_rad);
        p.publish(0, 0);
        return;
      }
      input.image = *camera;
      // The retained SDF camera has horizontal FOV 1.047 rad and square pixels.
      const double focal = input.image.width / (2 * std::tan(1.047 / 2));
      input.camera.intrinsics << focal, 0, input.image.width / 2., 0, focal,
          input.image.height / 2., 0, 0, 1;
      // The geometric solver's zero offset is at the physical pitch pivot,
      // not the chassis origin. Using chassis height makes a close target
      // drive the camera upward and out of view.
      for (const auto& frame : feedback.frames) {
        if (frame.first == "gimbal_pitch") {
          input.observer.base_pose.position = frame.second.position;
        }
      }
      for (const auto& frame : feedback.frames) {
        if (frame.first != "camera") {
          continue;
        }
        const auto base_from_world = truth.pose.orientation.conjugate();
        input.camera.camera_in_gimbal.position =
            gimbal_rotation.conjugate()
            * (base_from_world
               * (frame.second.position - input.observer.base_pose.position));
        input.camera.camera_in_gimbal.orientation = gimbal_rotation.conjugate()
                                                  * base_from_world
                                                  * frame.second.orientation;
      }
    }
    p.detections =
        dynamic_cast<core::IDetector&>(*p.detector).detect(input.image);
    const auto detected = std::chrono::steady_clock::now();
    dynamic_cast<core::ITracker&>(*p.tracker).track(input, p.detections);
    auto& solver = dynamic_cast<core::IAimSolver&>(*p.solver);
    p.prediction = dynamic_cast<core::ITracker&>(*p.tracker)
                       .predict(solver.predictionRequest(header.stamp_ns));
    p.solution = solver.solve(p.prediction, input.observer, header.stamp_ns);
    if (p.solution.status == core::DataStatus::kValid
        && p.solution.valid_until_ns > header.stamp_ns) {
      // 解算 pitch 为仰角；Gazebo +Y 关节正向是低头。
      p.sim.setGimbal(p.solution.yaw_rad, -p.solution.pitch_rad);
      ++p.valid;
    } else {
      // 失效时保持当前关节位置，清除上一帧仍在跟随的目标。
      p.sim.setGimbal(feedback.gimbal_yaw_rad, feedback.gimbal_pitch_rad);
    }
    p.error = std::hypot(std::remainder(std::atan2(in_base.y(), in_base.x())
                                            - feedback.gimbal_yaw_rad,
                                        2 * std::acos(-1.)),
                         std::atan2(in_base.z(), in_base.head<2>().norm())
                             + feedback.gimbal_pitch_rad);
    if (p.sim.rendersSensors()) {
      p.error =
          -1;  // No measured image-space angular error without a detection.
      if (!p.detections.detections.empty()) {
        const auto& box = p.detections.detections.front().bounding_box;
        p.error = std::hypot(
            std::atan((box.x + box.width * .5 - input.camera.intrinsics(0, 2))
                      / input.camera.intrinsics(0, 0)),
            std::atan((box.y + box.height * .5 - input.camera.intrinsics(1, 2))
                      / input.camera.intrinsics(1, 1)));
      }
    }
    p.truth_info.angular_error_rad = p.error;
    if (p.last_publish < 0 || t - p.last_publish >= .05 - 1e-9) {
      p.last_publish = t;
      const auto finished = std::chrono::steady_clock::now();
      p.publish(
          std::chrono::duration<double, std::milli>(finished - started).count(),
          std::chrono::duration<double, std::milli>(detected - started)
              .count());
    }
  }
  void AutoAimSimulation::stop(const core::DataHeader& header) {
    auto& p = *impl_;
    p.input.image.header = header;
    p.input.observer.status = core::DataStatus::kUnavailable;
    p.input.lidar_obstacles.clear();
    p.truth_info = {};
    p.detections = {};
    p.prediction = {};
    p.solution = {};
    p.publish(0, 0);
    const auto f = p.sim.controlState();
    p.sim.setGimbal(f.gimbal_yaw_rad, f.gimbal_pitch_rad);
  }
  std::size_t AutoAimSimulation::validSolutions() const {
    return impl_->valid;
  }
  double AutoAimSimulation::angularError() const {
    return impl_->error;
  }
}  // namespace pure::simulation
