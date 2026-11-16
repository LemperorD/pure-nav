#include "pure_nav/runtime.hpp"
#include <utility>

namespace pure::app {
NavigationRuntime::NavigationRuntime(NavigationConfig config,
    const core::INavigationFactory& factory, AutonomousModules modules)
    : config_(std::move(config)), modules_(std::move(modules)) {
  if ((!config_.mapping && !config_.autonomous) ||
      (config_.autonomous && config_.prior_map.empty()) ||
      (config_.mapping && config_.output_map.empty()))
    throw std::invalid_argument("incomplete navigation configuration");
  if (config_.autonomous && (!modules_.terrain || !modules_.planner || !modules_.controller
      || !modules_.decide || !modules_.register_scan || !modules_.robot.configured))
    throw std::invalid_argument("autonomous mode requires terrain, planner, controller, decision, registered scan adapter and robot capability");
  auto product = factory.createTypedProduct();
  auto* slam = dynamic_cast<core::ISlam*>(product.get());
  if (!slam) throw std::invalid_argument("SLAM factory returned wrong product");
  product.release();
  slam_.reset(slam);
  slam_->init();
  if (!config_.prior_map.empty()) slam_->setPriorMap(readMap(config_.prior_map));
  slam_->setMode(config_.mapping ? core::ISlam::SlamMode::kMapping : core::ISlam::SlamMode::kLocalization);
  if (config_.autonomous) {
    modules_.terrain->init();
    modules_.planner->init();
    modules_.controller->init();
    if (!std::isfinite(controllerFrequency()) || controllerFrequency() <= 0 || controllerFrequency() > 10000)
      throw std::invalid_argument("controller frequency must be in (0,10000] Hz");
  }
}
void NavigationRuntime::process(const core::LocalizationInput& input) {
  // Algorithms run on the sensor worker without holding the snapshot lock.
  // Independent control can therefore stop while planning is slow or failing.
  {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    trajectory_ = {};
  }
  auto state = slam_->localize(input);
  if (config_.mapping) map_ = slam_->map(input);
  core::TerrainMap terrain;
  core::NavigationGoal goal;
  core::Trajectory trajectory;
  if (config_.autonomous && state.state == core::LocalizationState::kTracking) {
    auto terrain_input = modules_.register_scan(input, state);
    if (terrain_input.registered_scan.header.frame != state.header.frame
        || terrain_input.registered_scan.header.sequence != state.scan_sequence
        || terrain_input.registered_scan.header.session != state.scan_session)
      throw std::invalid_argument("registered scan identity/frame mismatch");
    terrain_input.state = state;
    terrain_input.robot = modules_.robot;
    terrain = modules_.terrain->analyze(terrain_input);
    goal = modules_.decide(state);
    const auto now = state.header.stamp_ns;
    if (goal.task != core::NavigationTask::kHold && goal.header.frame == state.header.frame
        && goal.header.stamp_ns <= now && goal.valid_until_ns >= now
        && terrain.status == core::DataStatus::kValid) {
      core::PlanningInput planning{state, goal, terrain, modules_.robot};
      auto global = modules_.planner->globalPlan(planning);
      if (global.status == core::PlanStatus::kReady && global.task_id == goal.task_id)
        trajectory = modules_.planner->localPlan(planning, global);
    }
  }
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  state_ = std::move(state);
  terrain_ = std::move(terrain);
  goal_ = std::move(goal);
  trajectory_ = std::move(trajectory);
}
core::ChassisCommand NavigationRuntime::control(core::Timestamp now, double dt) {
  core::ControlInput input;
  core::NavigationGoal goal;
  {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    input = {now, dt, state_, trajectory_, terrain_, modules_.robot};
    goal = goal_;
  }
  const auto& state = input.state;
  const auto& trajectory = input.trajectory;
  const auto& terrain = input.terrain;
  core::ChassisCommand stop;
  stop.header.stamp_ns = now;
  stop.header.frame = core::Frame::kBase;
  if (!config_.autonomous || !std::isfinite(dt) || dt <= 0
      || state.state != core::LocalizationState::kTracking || state.header.stamp_ns > now
      || state.valid_until_ns < now || goal.valid_until_ns < now
      || trajectory.status != core::PlanStatus::kReady || trajectory.waypoints.empty()
      || trajectory.header.stamp_ns > now || trajectory.valid_until_ns < now
      || trajectory.task_id != goal.task_id || trajectory.header.frame != state.header.frame
      || trajectory.terrain_session != terrain.surface.header.session
      || trajectory.terrain_sequence != terrain.surface.header.sequence
      || terrain.status != core::DataStatus::kValid || terrain.surface.valid_until_ns < now) return stop;
  auto command = modules_.controller->control(input);
  if (command.status != core::DataStatus::kValid || command.header.frame != core::Frame::kBase
      || command.header.stamp_ns > now || command.valid_until_ns < now
      || !command.linear_velocity.allFinite() || !std::isfinite(command.yaw_rate_rps)) return stop;
  return command;
}
double NavigationRuntime::controllerFrequency() const noexcept {
  return modules_.controller ? modules_.controller->getFreq() : 0;
}
std::size_t NavigationRuntime::workerCount() const noexcept { return config_.autonomous ? 2 : 1; }
void NavigationRuntime::saveMap() const {
  if (config_.mapping) writeMap(config_.output_map, map_);
}
} // namespace pure::app
