#include <unistd.h>

#include <chrono>
#include <fstream>
#include <future>
#include <iostream>

#include "nav_common/runtime/navigation_runtime.hpp"
using namespace pure;
void check(bool value) {
  if (!value) {
    throw std::runtime_error("check failed");
  }
}
template <class F>
void rejects(F f) {
  bool rejected = false;
  try {
    f();
  } catch (const std::exception&) {
    rejected = true;
  }
  check(rejected);
}
struct Slam final : core::ISlam {
  SlamMode mode{SlamMode::kMapping};
  bool prior{false};
  std::function<void()> before_localize;
  core::LocalizationState tracking{core::LocalizationState::kTracking};
  core::Vec3d angular_velocity{core::Vec3d::Zero()};
  int maps{0};
  std::size_t point_count{6};
  void init() override {
  }
  double getFreq() const noexcept override {
    return 0;
  }
  SlamMode getMode() const noexcept override {
    return mode;
  }
  void setMode(SlamMode m) override {
    mode = m;
  }
  void setPriorMap(const core::PointCloudMap&) override {
    prior = true;
  }
  core::NavigationState localize(const core::LocalizationInput& i) override {
    if (before_localize) {
      before_localize();
    }
    core::NavigationState s;
    s.angular_velocity = angular_velocity;
    s.header = i.scan.header;
    s.header.frame = core::Frame::kMap;
    s.state = tracking;
    s.valid_until_ns = 100;
    s.scan_sequence = i.scan.header.sequence;
    s.scan_session = i.scan.header.session;
    return s;
  }
  core::PointCloudMap map(const core::LocalizationInput&) override {
    ++maps;
    core::PointCloudMap m;
    m.header.frame = core::Frame::kMap;
    m.complete = true;
    m.points.resize(point_count);
    return m;
  }
};
struct Terrain final : core::ITerrain {
  void init() override {
  }
  double getFreq() const noexcept override {
    return 0;
  }
  core::TerrainMap analyze(const core::TerrainInput&) override {
    core::TerrainMap t;
    t.status = core::DataStatus::kValid;
    t.surface.valid_until_ns = 100;
    return t;
  }
};
struct Planner final : core::IPlan {
  std::function<void()> before_plan;
  core::PlanStatus status{core::PlanStatus::kReady};
  core::ChassisMotion motion;
  void init() override {
  }
  double getFreq() const noexcept override {
    return 0;
  }
  core::Trajectory globalPlan(const core::PlanningInput& i) override {
    motion = i.motion;
    if (before_plan) {
      before_plan();
    }
    core::Trajectory t;
    t.header.frame = core::Frame::kMap;
    t.task_id = i.goal.task_id;
    t.status = status;
    t.valid_until_ns = 100;
    t.waypoints.resize(1);
    return t;
  }
  core::Trajectory localPlan(const core::PlanningInput& i,
                             const core::Trajectory& t) override {
    motion = i.motion;
    auto local = t;
    local.status = status;
    return local;
  }
};
struct Controller final : core::IControl {
  int calls{0};
  core::ChassisMotion motion;
  void init() override {
  }
  double getFreq() const noexcept override {
    return 50;
  }
  core::ControlAlgorithm getCtrlAlg() const noexcept override {
    return core::ControlAlgorithm::kPid;
  }
  core::ChassisCommand control(const core::ControlInput& i) override {
    ++calls;
    motion = i.motion;
    core::ChassisCommand c;
    c.header.frame = core::Frame::kBase;
    c.header.stamp_ns = i.now_ns;
    c.valid_until_ns = 100;
    c.status = core::DataStatus::kValid;
    return c;
  }
};
int main() {
  const auto dir = std::filesystem::temp_directory_path()
                 / ("pure-nav-runtime-" + std::to_string(getpid()));
  try {
    std::filesystem::create_directories(dir);
    const auto yaml = dir / "nav.yaml";
    auto config = [&](const std::string& mode, const std::string& motion,
                      const std::string& prior) {
      std::ofstream(yaml) << "version: 1\nmode: " << mode
                          << "\nmotion: " << motion
                          << "\nalgorithms: {slam: superlio, planner: "
                             "jps_bspline, controller: omni_pid}\nprior_map: '"
                          << prior << "'\noutput_map: '"
                          << (mode == "mapping"
                                  ? (prior.empty() ? "new.xyz" : "next.xyz")
                                  : "")
                          << "'\nscans: []\n";
      return app::loadNavigationConfig(yaml);
    };
    for (const auto mount : {"chassis", "gimbal", "invalid"}) {
      config("mapping", "remote", "");
      std::ofstream(yaml, std::ios::app)
          << "frames: {lidar_mount: " << mount << "}\n";
      if (std::string(mount) == "invalid") {
        rejects([&] { app::loadNavigationConfig(yaml); });
      } else {
        const auto selected = app::loadNavigationConfig(yaml);
        check(selected.explicit_mount);
        check((selected.lidar_mount == app::LidarMount::kGimbal)
              == (std::string(mount) == "gimbal"));
      }
    }
    auto c = config("mapping", "remote", "");
    check(c.slam_algorithm == "superlio"
          && c.planner_algorithm == "jps_bspline");
    std::ofstream(yaml, std::ios::app) << "backend: plugins/vehicle.so\n";
    check(app::loadNavigationConfig(yaml).backend
          == dir / "plugins/vehicle.so");
    std::ofstream(yaml, std::ios::app) << "slam_config: not-allowed.yaml\n";
    rejects([&] { app::loadNavigationConfig(yaml); });
    config("mapping", "remote", "");
    std::ofstream(yaml, std::ios::app)
        << "scheduling: {local_planning_hz: 0}\n";
    rejects([&] { app::loadNavigationConfig(yaml); });
    rejects([&] { config("navigation", "remote", "prior.xyz"); });
    rejects([&] { config("mapping", "autonomous", ""); });
    config("mapping", "remote", "");
    std::ofstream(yaml, std::ios::app) << "debug_snapshot: output.xyz\n";
    // 使用实际配置的输出路径检验冲突。
    check(app::loadNavigationConfig(yaml).debug_snapshot == dir / "output.xyz");
    std::ofstream(yaml)
        << "mode: mapping\nmotion: remote\n"
        << "algorithms: {slam: superlio}\noutput_map: same.xyz\n"
        << "debug_snapshot: same.xyz\n";
    rejects([&] { app::loadNavigationConfig(yaml); });
    // The derived command path must not overwrite maps either.
    std::ofstream(yaml)
        << "version: 1\nmode: mapping\nmotion: remote\n"
        << "algorithms: {slam: superlio}\noutput_map: state.json.goal.json\n"
        << "debug_snapshot: state.json\nweb_goals: true\n";
    rejects([&] { app::loadNavigationConfig(yaml); });
    config("mapping", "remote", "");
    std::ofstream(yaml, std::ios::app)
        << "recording: {directory: recordings, stationary_stop_s: 4.5, "
           "pre_roll_s: 0.5, motion_yaw_rate_rps: 0.25}\n";
    const auto recorded = app::loadNavigationConfig(yaml);
    check(recorded.recording.directory == dir / "recordings");
    check(std::abs(recorded.recording.stationary_stop_s - 4.5) < 1e-9);
    check(std::abs(recorded.recording.pre_roll_s - 0.5) < 1e-9);
    check(std::abs(recorded.recording.motion_yaw_rate_rps - 0.25) < 1e-9);
    std::ofstream(yaml)
        << "version: 1\nmode: mapping\nmotion: remote\n"
        << "algorithms: {slam: superlio}\noutput_map: new.xyz\n"
        << "recording: {directory: recordings, stationary_stop_s: 0}\n";
    rejects([&] { app::loadNavigationConfig(yaml); });
    std::ofstream(yaml) << "version: 1\nmode: mapping\nmotion: remote\n"
                        << "algorithms: {slam: superlio}\noutput_map: new.xyz\n"
                        << "debug_snapshot: recordings\n"
                        << "recording: {directory: recordings}\n";
    rejects([&] { app::loadNavigationConfig(yaml); });
    c = config("mapping", "remote", "");
    Slam* slam = nullptr;
    core::NavigationFactory<Slam> factory([&] {
      auto s = std::make_unique<Slam>();
      slam = s.get();
      return s;
    });
    {
      auto mounted = c;
      mounted.explicit_mount = true;
      mounted.lidar_mount = app::LidarMount::kGimbal;
      mounted.occupancy_mapping = false;
      app::AutonomousModules adapters;
      bool stale = false;
      adapters.tracking_from_base = [&](auto stamp, auto mount) {
        check(mount == app::LidarMount::kGimbal);
        app::TrackingFromBase t;
        t.pose.position = {1, 2, 0};
        t.pose.orientation = Eigen::AngleAxisd(std::acos(-1.) / 2,
                                               core::Vec3d::UnitZ());
        t.linear_velocity = {0, 3, 0};
        t.angular_velocity = {0, 0, 2};
        t.stamp_ns = stamp + (stale ? 1 : 0);
        t.valid_until_ns = 80;
        return t;
      };
      app::NavigationRuntime transformed(mounted, factory, std::move(adapters));
      slam->angular_velocity = {0, 0, 1};
      auto state = transformed.localize({});
      check(state.tracked_frame == core::Frame::kBase);
      check((state.pose.position - core::Vec3d(1, 2, 0)).norm() < 1e-9);
      check((state.linear_velocity - core::Vec3d(-2, 4, 0)).norm() < 1e-9);
      check(std::abs(state.angular_velocity.z() - 3) < 1e-9);
      check(state.valid_until_ns == 80);
      stale = true;
      check(transformed.localize({}).state == core::LocalizationState::kLost);
      app::NavigationRuntime mapping_only(mounted, factory);
      check(mapping_only.localize({}).tracked_frame == core::Frame::kImu);
    }
    app::NavigationRuntime remote(c, factory);
    check(remote.workerCount() == 1);
    rejects([&] { remote.saveMap(); });
    remote.process({});
    remote.saveMap();
    check(slam->maps == 1 && app::readMap(c.output_map).points.size() == 6);
    slam->point_count = 40001;
    remote.process({});
    const auto debug = remote.debugSnapshot();
    check(debug.map.points.size() <= 20000 && !debug.map.points.empty());
    check(debug.state.header.frame == core::Frame::kMap);
    slam->point_count = 6;
    remote.process({});
    const auto original = std::filesystem::file_size(c.output_map);
    auto invalid = app::readMap(c.output_map);
    invalid.points[0].intensity = NAN;
    rejects([&] { app::writeMap(c.output_map, invalid); });
    check(std::filesystem::file_size(c.output_map) == original);
    for (const bool mapping : {true, false}) {
      c = config(mapping ? "mapping" : "navigation", "autonomous", "new.xyz");
      // Use another output so the prior remains immutable.
      // This fixture exercises scheduling with intentionally empty scans.
      c.occupancy_mapping = false;
      c.output_map = mapping ? dir / "next.xyz" : std::filesystem::path{};
      app::AutonomousModules m;
      m.terrain = std::make_unique<Terrain>();
      auto planner = std::make_unique<Planner>();
      auto* observed_planner = planner.get();
      m.planner = std::move(planner);
      auto local_planner = std::make_unique<Planner>();
      auto* observed_local = local_planner.get();
      m.local_planner = std::move(local_planner);
      auto controller = std::make_unique<Controller>();
      auto* observed = controller.get();
      m.controller = std::move(controller);
      m.robot.configured = true;
      core::NavigationTask task = core::NavigationTask::kGoTo;
      m.decide = [&](const auto&) {
        core::NavigationGoal g;
        g.header.frame = core::Frame::kMap;
        g.task = task;
        g.task_id = 12;
        g.valid_until_ns = 100;
        return g;
      };
      std::promise<void> localized, preprocessed;
      auto localized_ready = localized.get_future().share();
      auto preprocessed_ready = preprocessed.get_future().share();
      m.preprocess = [&](const auto& input) {
        preprocessed.set_value();
        if (localized_ready.wait_for(std::chrono::seconds(1))
            != std::future_status::ready) {
          throw std::runtime_error(
              "localization did not overlap preprocessing");
        }
        return input;
      };
      m.register_scan = [](const auto& input, const auto& s) {
        core::TerrainInput i;
        i.registered_scan = input.scan;
        i.registered_scan.header.frame = s.header.frame;
        return i;
      };
      app::NavigationRuntime runtime(c, factory, std::move(m));
      check(slam->prior && runtime.workerCount() == 8);
      slam->before_localize = [&] {
        localized.set_value();
        if (preprocessed_ready.wait_for(std::chrono::seconds(1))
            != std::future_status::ready) {
          throw std::runtime_error(
              "preprocessing did not overlap localization");
        }
      };
      auto localizing = std::async(std::launch::async,
                                   [&] { return runtime.localize({}); });
      auto preparing = std::async(std::launch::async,
                                  [&] { return runtime.preprocess({}); });
      const auto state = localizing.get();
      const auto input = preparing.get();
      slam->before_localize = {};
      runtime.perceive(input, state);
      runtime.decide();
      runtime.planGlobal();
      runtime.planLocal();
      check(slam->maps == (mapping ? 1 : 0));
      check(runtime.control(1, .02).status == core::DataStatus::kValid);
      check(observed->motion.mode == core::ChassisMotionMode::kPathNormal);
      check(runtime.setChassisMotion({core::ChassisMotionMode::kSpin, -1.}));
      check(!runtime.setChassisMotion({core::ChassisMotionMode::kSpin, NAN}));
      check(runtime.chassisMotion().spin_rate_rps == -1.);
      check(runtime.control(2, .02).status == core::DataStatus::kValid
            && observed->calls == 2 && observed->motion.spin_rate_rps == -1.);
      check(runtime.control(101, .02).status != core::DataStatus::kValid
            && observed->calls == 2);
      check(runtime.control(3, NAN).status != core::DataStatus::kValid);
      // A blocked planning worker must not block independent control/stop.
      std::promise<void> planning_started, release_planning;
      auto release = release_planning.get_future().share();
      observed_planner->status = core::PlanStatus::kArrived;
      observed_planner->before_plan = [&] {
        planning_started.set_value();
        release.wait();
      };
      auto processing = std::async(std::launch::async,
                                   [&] { runtime.planGlobal(); });
      planning_started.get_future().wait();
      auto local_planning = std::async(std::launch::async,
                                       [&] { runtime.planLocal(); });
      const auto local_ready = local_planning.wait_for(
          std::chrono::milliseconds(500));
      auto controlling = std::async(std::launch::async,
                                    [&] { return runtime.control(4, .02); });
      const auto ready = controlling.wait_for(std::chrono::milliseconds(500));
      release_planning.set_value();
      processing.get();
      local_planning.get();
      check(local_ready == std::future_status::ready);
      check(ready == std::future_status::ready);
      check(controlling.get().status == core::DataStatus::kValid);
      for (const auto* stage : {observed_planner, observed_local}) {
        check(stage->motion.mode == core::ChassisMotionMode::kSpin
              && stage->motion.spin_rate_rps == -1.);
      }

      // 全局到达后继续刷新局部轨迹，避免沿用上次运动中的结果。
      observed_local->status = core::PlanStatus::kArrived;
      runtime.planLocal();
      check(runtime.debugSnapshot().trajectory.status
            == core::PlanStatus::kArrived);
      check(runtime.control(5, .02).status == core::DataStatus::kValid
            && observed->motion.mode == core::ChassisMotionMode::kSpin);

      // 控制周期直接采用新模式，下一局部周期仍可复核缓存的到达路线。
      check(runtime.setChassisMotion({core::ChassisMotionMode::kPathNormal}));
      check(runtime.control(6, .02).status == core::DataStatus::kValid
            && observed->motion.mode == core::ChassisMotionMode::kPathNormal);
      observed_local->status = core::PlanStatus::kReady;
      runtime.planLocal();
      check(observed_local->motion.mode == core::ChassisMotionMode::kPathNormal
            && runtime.debugSnapshot().trajectory.status
                   == core::PlanStatus::kReady);
      task = core::NavigationTask::kHold;
      runtime.decide();
      check(runtime.control(7, .02).status != core::DataStatus::kValid);
      task = core::NavigationTask::kGoTo;
      // A delayed pre-loss perception result must not restore terrain after
      // recovery.
      core::LocalizationInput scan;
      scan.scan.header.stamp_ns = 10;
      const auto old_state = runtime.localize(scan);
      slam->tracking = core::LocalizationState::kLost;
      scan.scan.header.stamp_ns = 20;
      runtime.localize(scan);
      check(runtime.control(21, .02).status != core::DataStatus::kValid);
      slam->tracking = core::LocalizationState::kTracking;
      scan.scan.header.stamp_ns = 30;
      runtime.localize(scan);
      scan.scan.header.stamp_ns = 10;
      runtime.perceive(scan, old_state);
      runtime.decide();
      runtime.planLocal();
      check(runtime.control(31, .02).status != core::DataStatus::kValid);
      if (mapping) {
        runtime.saveMap();
        check(std::filesystem::exists(c.output_map));
      }
    }
    std::filesystem::remove_all(dir);
    std::cout << "runtime tests passed\n";
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    std::filesystem::remove_all(dir);
    return 1;
  }
}
