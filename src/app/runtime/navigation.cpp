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
  // Invalidate the previous plan before any call which may fail.
  trajectory_ = {};
  state_ = slam_->localize(input);
  if (config_.mapping) map_ = slam_->map(input);
  if (!config_.autonomous || state_.state != core::LocalizationState::kTracking) return;
  auto terrain_input = modules_.register_scan(input, state_);
  if (terrain_input.registered_scan.header.frame != state_.header.frame
      || terrain_input.registered_scan.header.sequence != state_.scan_sequence
      || terrain_input.registered_scan.header.session != state_.scan_session)
    throw std::invalid_argument("registered scan identity/frame mismatch");
  terrain_input.state = state_;
  terrain_input.robot = modules_.robot;
  terrain_ = modules_.terrain->analyze(terrain_input);
  goal_ = modules_.decide(state_);
  const auto now = state_.header.stamp_ns;
  if (goal_.task == core::NavigationTask::kHold || goal_.header.frame != state_.header.frame
      || goal_.header.stamp_ns > now || goal_.valid_until_ns < now
      || terrain_.status != core::DataStatus::kValid) return;
  core::PlanningInput planning{state_, goal_, terrain_, modules_.robot};
  auto global = modules_.planner->globalPlan(planning);
  if (global.status == core::PlanStatus::kReady && global.task_id == goal_.task_id)
    trajectory_ = modules_.planner->localPlan(planning, global);
}
core::ChassisCommand NavigationRuntime::control(core::Timestamp now, double dt) {
  core::ChassisCommand stop;
  stop.header.stamp_ns = now;
  stop.header.frame = core::Frame::kBase;
  if (!config_.autonomous || !std::isfinite(dt) || dt <= 0
      || state_.state != core::LocalizationState::kTracking || state_.header.stamp_ns > now
      || state_.valid_until_ns < now || goal_.valid_until_ns < now
      || trajectory_.status != core::PlanStatus::kReady || trajectory_.waypoints.empty()
      || trajectory_.header.stamp_ns > now || trajectory_.valid_until_ns < now
      || trajectory_.task_id != goal_.task_id || trajectory_.header.frame != state_.header.frame
      || trajectory_.terrain_session != terrain_.surface.header.session
      || trajectory_.terrain_sequence != terrain_.surface.header.sequence
      || terrain_.status != core::DataStatus::kValid || terrain_.surface.valid_until_ns < now) return stop;
  auto command = modules_.controller->control({now, dt, state_, trajectory_, terrain_, modules_.robot});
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
