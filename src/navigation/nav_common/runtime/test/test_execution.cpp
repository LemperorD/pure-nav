#include "nav_common/runtime/navigation_execution.hpp"
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <future>
#include <iostream>
#include <limits>
#include <thread>
#include <unistd.h>
using namespace pure;
using namespace std::chrono_literals;
namespace {
constexpr auto forever = std::numeric_limits<core::Timestamp>::max();
void check(bool value) { if (!value) throw std::runtime_error("execution check failed"); }
struct Probe {
  std::mutex mutex;
  std::condition_variable cv;
  bool localized{false}, prepared{false}, release_global{false};
  std::atomic<int> global{0}, local{0}, commands{0};
};
struct Slam final : core::ISlam {
  Probe& probe;
  explicit Slam(Probe& p) : probe(p) {}
  void init() override {}
  double getFreq() const noexcept override { return 0; }
  SlamMode getMode() const noexcept override { return SlamMode::kLocalization; }
  void setMode(SlamMode) override {}
  void setPriorMap(const core::PointCloudMap&) override {}
  core::PointCloudMap map(const core::LocalizationInput&) override { return {}; }
  core::NavigationState localize(const core::LocalizationInput& input) override {
    std::unique_lock<std::mutex> lock(probe.mutex);
    probe.localized = true; probe.cv.notify_all();
    if (!probe.cv.wait_for(lock, 1s, [&] { return probe.prepared; }))
      throw std::runtime_error("preprocessing did not overlap SLAM");
    core::NavigationState state;
    state.header = input.scan.header; state.header.frame = core::Frame::kMap;
    state.scan_sequence = input.scan.header.sequence; state.scan_session = input.scan.header.session;
    state.state = core::LocalizationState::kTracking; state.valid_until_ns = forever;
    return state;
  }
};
struct Terrain final : core::ITerrain {
  void init() override {}
  double getFreq() const noexcept override { return 0; }
  core::TerrainMap analyze(const core::TerrainInput& input) override {
    core::TerrainMap terrain; terrain.status = core::DataStatus::kValid;
    terrain.surface.header = input.state.header; terrain.surface.valid_until_ns = forever;
    return terrain;
  }
};
struct Planner final : core::IPlan {
  Probe& probe;
  explicit Planner(Probe& p) : probe(p) {}
  void init() override {}
  double getFreq() const noexcept override { return 10; }
  core::Trajectory globalPlan(const core::PlanningInput& input) override {
    if (++probe.global >= 2) {
      std::unique_lock<std::mutex> lock(probe.mutex);
      probe.cv.wait(lock, [&] { return probe.release_global; });
    }
    core::Trajectory t; t.header = input.state.header; t.task_id = input.goal.task_id;
    t.terrain_session = input.terrain.surface.header.session;
    t.terrain_sequence = input.terrain.surface.header.sequence;
    t.valid_until_ns = forever; t.status = core::PlanStatus::kReady; t.waypoints.resize(1);
    return t;
  }
  core::Trajectory localPlan(const core::PlanningInput&, const core::Trajectory& route) override {
    ++probe.local; return route;
  }
};
struct Controller final : core::IControl {
  void init() override {}
  double getFreq() const noexcept override { return 100; }
  core::ControlAlgorithm getCtrlAlg() const noexcept override { return core::ControlAlgorithm::kPid; }
  core::ChassisCommand control(const core::ControlInput& input) override {
    core::ChassisCommand c; c.header.frame = core::Frame::kBase;
    c.header.stamp_ns = input.now_ns; c.valid_until_ns = forever; c.status = core::DataStatus::kValid;
    return c;
  }
};
struct Backend final : app::NavigationBackend {
  Probe& probe;
  int scans{0};
  bool fail_input{false};
  core::ChassisCommand last;
  explicit Backend(Probe& p) : probe(p) {}
  app::AutonomousModules modules() override { return {}; }
  InputStatus next(core::LocalizationInput& input) override {
    if (fail_input) throw std::runtime_error("sensor failure");
    if (scans++) return InputStatus::kWaiting;
    input.scan.header.stamp_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    input.scan.header.session = 1; input.scan.header.sequence = 7;
    input.scan.header.frame = core::Frame::kLidar;
    return InputStatus::kScan;
  }
  void publish(const core::ChassisCommand& command) override {
    last = command;
    if (command.status == core::DataStatus::kValid) ++probe.commands;
  }
};
}
int main() {
  const auto dir = std::filesystem::temp_directory_path() / ("pure-nav-execution-" + std::to_string(getpid()));
  try {
    std::filesystem::create_directories(dir);
    core::PointCloudMap map; map.header.frame = core::Frame::kMap; map.complete = true; map.points.resize(6);
    app::writeMap(dir / "prior.xyz", map);
    for (const bool fail : {false, true}) {
      Probe probe;
      app::NavigationConfig config; config.mapping = false; config.autonomous = true;
      config.prior_map = dir / "prior.xyz";
      config.decision_hz = 100; config.global_planning_hz = 20; config.local_planning_hz = 100;
      app::AutonomousModules modules;
      modules.terrain = std::make_unique<Terrain>(); modules.planner = std::make_unique<Planner>(probe);
      modules.local_planner = std::make_unique<Planner>(probe); modules.controller = std::make_unique<Controller>();
      modules.robot.configured = true;
      modules.preprocess = [&](const auto& input) {
        if (fail) throw std::runtime_error("preprocessing failure");
        std::unique_lock<std::mutex> lock(probe.mutex);
        probe.prepared = true; probe.cv.notify_all();
        if (!probe.cv.wait_for(lock, 1s, [&] { return probe.localized; }))
          throw std::runtime_error("SLAM did not overlap preprocessing");
        return input;
      };
      modules.register_scan = [](const auto& input, const auto& state) {
        core::TerrainInput t; t.registered_scan = input.scan; t.registered_scan.header.frame = state.header.frame; return t;
      };
      modules.decide = [](const auto& state) {
        core::NavigationGoal goal; goal.header = state.header; goal.task_id = 1;
        goal.task = core::NavigationTask::kGoTo; goal.valid_until_ns = forever; return goal;
      };
      core::NavigationFactory<Slam> factory([&] { return std::make_unique<Slam>(probe); });
      app::NavigationRuntime runtime(config, factory, std::move(modules));
      Backend backend(probe);
      std::atomic<bool> stop{false};
      auto run = std::async(std::launch::async, [&] { app::runNavigation(runtime, config, backend, [&] { return stop.load(); }); });
      bool independent = fail;
      if (!fail) {
        const auto deadline = std::chrono::steady_clock::now() + 2s;
        while (probe.global < 2 && std::chrono::steady_clock::now() < deadline) std::this_thread::sleep_for(5ms);
        const auto local = probe.local.load(), commands = probe.commands.load();
        std::this_thread::sleep_for(80ms);
        independent = probe.global == 2 && probe.local >= local + 3 && probe.commands >= commands + 3;
      }
      if (fail) check(run.wait_for(2s) == std::future_status::ready);
      stop = true;
      { std::lock_guard<std::mutex> lock(probe.mutex); probe.release_global = true; probe.cv.notify_all(); }
      bool rejected = false;
      try { run.get(); } catch (const std::runtime_error&) { rejected = true; }
      check(independent && rejected == fail);
      check(backend.last.status != core::DataStatus::kValid && backend.last.linear_velocity.isZero());
    }
    std::filesystem::remove_all(dir);
    std::cout << "execution tests passed\n";
  } catch (const std::exception& error) {
    std::filesystem::remove_all(dir); std::cerr << error.what() << '\n'; return 1;
  }
}
