#include "nav_common/runtime/navigation_runtime.hpp"

#include <algorithm>
#include <chrono>
#include <utility>

#include "perception/M-detector/m_detector.hpp"
#include "perception/ROG-Map/rog_map.hpp"

namespace pure::app {
  namespace {
    core::PointCloudMap sampleDebugCloud(const core::PointCloudMap& source) {
      constexpr std::size_t kPointLimit = 20000;
      core::PointCloudMap sampled;
      sampled.header = source.header;
      sampled.complete = source.complete;
      sampled.end_ns = source.end_ns;
      const auto count = source.points.size();
      const auto stride = std::max<std::size_t>(
          1, count / kPointLimit + (count % kPointLimit != 0));
      sampled.points.reserve(std::min(count, kPointLimit));
      for (std::size_t i = 0; i < count; i += stride) {
        if (source.points[i].position.allFinite()) {
          sampled.points.push_back(source.points[i]);
        }
      }
      return sampled;
    }
  }  // namespace

  NavigationRuntime::NavigationRuntime(NavigationConfig config,
                                       const core::INavigationFactory& factory,
                                       AutonomousModules modules)
      : dynamic_tracker_(config.dynamic_tracker_options),
        config_(std::move(config)),
        modules_(std::move(modules)) {
    if ((!config_.mapping && !config_.autonomous)
        || (config_.autonomous && config_.prior_map.empty())
        || (config_.mapping && config_.output_map.empty())) {
      throw std::invalid_argument("incomplete navigation configuration");
    }
    if (config_.autonomous
        && (!modules_.terrain || !modules_.planner || !modules_.local_planner
            || !modules_.controller || !modules_.decide
            || !modules_.register_scan || !modules_.robot.configured)) {
      throw std::invalid_argument(
          "autonomous mode requires terrain, planner, controller, decision, "
          "registered scan adapter and robot capability");
    }

    if (config_.autonomous && config_.explicit_mount
        && !modules_.tracking_from_base) {
      throw std::invalid_argument(
          "explicit lidar mount requires tracking_from_base "
          "calibration/feedback adapter");
    }
    if (config_.occupancy_mapping) {
      occupancy_mapper_ = std::make_unique<perception::RogMap>();
    }
    if (config_.autonomous && config_.use_m_detector
        && !modules_.track_obstacles) {
      motion_segmentation_ = std::make_unique<perception::MDetector>();
    }
    auto product = factory.createTypedProduct();
    auto* slam = dynamic_cast<core::ISlam*>(product.get());
    if (!slam) {
      throw std::invalid_argument("SLAM factory returned wrong product");
    }
    product.release();
    slam_.reset(slam);

    slam_->init();
    if (!config_.prior_map.empty()) {
      map_ = readMap(config_.prior_map);
      slam_->setPriorMap(map_);
    }
    slam_->setMode(config_.mapping ? core::ISlam::SlamMode::kMapping
                                   : core::ISlam::SlamMode::kLocalization);

    if (config_.autonomous) {
      modules_.terrain->init();
      modules_.planner->init();
      modules_.local_planner->init();
      modules_.controller->init();
      if (!std::isfinite(controllerFrequency()) || controllerFrequency() <= 0
          || controllerFrequency() > 10000) {
        throw std::invalid_argument(
            "controller frequency must be in (0,10000] Hz");
      }
    }
  }

  void NavigationRuntime::process(const core::LocalizationInput& input) {
    const auto state = localize(input);
    if (!config_.autonomous) {
      return;
    }
    perceive(preprocess(input), state);
    decide();
    planGlobal();
    planLocal();
  }

  core::NavigationState NavigationRuntime::localize(
      const core::LocalizationInput& input) {
    // 定位和建图共享估计器状态，必须由同一个线程顺序调用。
    auto state = slam_->localize(input);
    auto map = config_.mapping ? slam_->map(input) : core::PointCloudMap{};

    if (config_.explicit_mount) {
      state.tracked_frame = core::Frame::kImu;
    }
    // LIO stays in its rigid IMU frame. Never feed a moving gimbal IMU as
    // chassis measurements or replace the fixed lidar/IMU extrinsic with a
    // joint angle.
    if (config_.explicit_mount && modules_.tracking_from_base) {
      const auto t = modules_.tracking_from_base(state.header.stamp_ns,
                                                 config_.lidar_mount);
      const double norm = t.pose.orientation.norm();
      if (t.stamp_ns != state.header.stamp_ns || t.valid_until_ns < t.stamp_ns
          || !t.pose.position.allFinite() || !std::isfinite(norm)
          || std::abs(norm - 1.) > 1e-6 || !t.linear_velocity.allFinite()
          || !t.angular_velocity.allFinite()) {
        state.state = core::LocalizationState::kLost;
        state.valid_until_ns = state.header.stamp_ns;
      } else {
        state.tracked_frame = core::Frame::kBase;
        const auto rotation = state.pose.orientation;
        state.linear_velocity += rotation
                               * (state.angular_velocity.cross(t.pose.position)
                                  + t.linear_velocity);
        state.pose.position += rotation * t.pose.position;
        state.pose.orientation = rotation * t.pose.orientation;
        state.angular_velocity = t.pose.orientation.conjugate()
                               * (state.angular_velocity + t.angular_velocity);
        state.valid_until_ns = std::min(state.valid_until_ns, t.valid_until_ns);
      }
    }

    std::shared_ptr<const core::GridMap3D> occupancy;
    core::PointCloudMap esdf;
    core::PointCloudMap scan;
    if (!config_.autonomous
        && (occupancy_mapper_ || !config_.debug_snapshot.empty())) {
      auto registered = slam_->registeredScan();
      if (occupancy_mapper_
          && state.state != core::LocalizationState::kTracking) {
        occupancy_mapper_->init();
      }
      if (registered) {
        if (occupancy_mapper_
            && state.state == core::LocalizationState::kTracking) {
          registered->state = state;
          occupancy = occupancy_mapper_->update(*registered);
          esdf = occupancy_mapper_->distanceSlice(state.pose.position.z() + .2);
        }
        if (!config_.debug_snapshot.empty()
            && (state.state == core::LocalizationState::kTracking
                || state.state == core::LocalizationState::kInitializing)) {
          scan = sampleDebugCloud(registered->registered_scan);
        }
      }
    }

    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    if (state.header.session != state_.header.session
        || state.header.frame != state_.header.frame
        || state.state != core::LocalizationState::kTracking) {
      ++state_epoch_;
      perception_floor_ = state.header.stamp_ns;
      goal_ = {};
      terrain_ = {};
      occupancy_.reset();
      surface_.reset();
      esdf_ = {};
      debug_scan_ = {};
      global_route_ = {};
      trajectory_ = {};
    }
    if (config_.mapping) {
      map_ = std::move(map);
    }
    if (!config_.autonomous) {
      occupancy_ = std::move(occupancy);
      esdf_ = std::move(esdf);
      debug_scan_ = std::move(scan);
    }
    state_ = state;
    return state;
  }

  core::LocalizationInput NavigationRuntime::preprocess(
      const core::LocalizationInput& input) {
    auto result = modules_.preprocess ? modules_.preprocess(input) : input;
    const auto& original = input.scan;
    const auto& processed = result.scan;
    if (original.header.session != processed.header.session
        || original.header.sequence != processed.header.sequence
        || original.header.stamp_ns != processed.header.stamp_ns
        || original.end_ns != processed.end_ns
        || original.header.frame != processed.header.frame) {
      throw std::invalid_argument(
          "preprocessing must preserve scan identity, time and frame");
    }
    return result;
  }

  void NavigationRuntime::perceive(const core::LocalizationInput& input,
                                   const core::NavigationState& state) {
    if (!config_.autonomous
        || state.state != core::LocalizationState::kTracking) {
      return;
    }
    std::uint64_t epoch;
    {
      std::lock_guard<std::mutex> lock(snapshot_mutex_);
      if (state.header.session != state_.header.session
          || state.header.frame != state_.header.frame
          || state.header.stamp_ns < perception_floor_
          || state_.state != core::LocalizationState::kTracking) {
        return;
      }
      epoch = state_epoch_;
    }

    auto terrain_input = modules_.register_scan(input, state);
    if (terrain_input.registered_scan.header.frame != state.header.frame
        || terrain_input.registered_scan.header.sequence != state.scan_sequence
        || terrain_input.registered_scan.header.session != state.scan_session) {
      throw std::invalid_argument("registered scan identity/frame mismatch");
    }
    terrain_input.state = state;
    terrain_input.robot = modules_.robot;
    // 算法计算期间不持有快照锁，控制线程可以继续读取状态。
    auto terrain = modules_.terrain->analyze(terrain_input);
    if (perception_epoch_ != epoch) {
      // A localization interruption invalidates the accumulated evidence even
      // when the estimator reuses its session id after recovery. Rebuild with
      // the same configured options rather than dropping back to defaults.
      dynamic_tracker_ = perception::DynamicTracker(
          config_.dynamic_tracker_options);
      if (motion_segmentation_) {
        motion_segmentation_->init();
      }
      if (occupancy_mapper_) {
        occupancy_mapper_->init();
      }
      perception_epoch_ = epoch;
    }
    if (modules_.track_obstacles) {
      terrain.dynamic_obstacles = modules_.track_obstacles(terrain_input);
    } else if (motion_segmentation_) {
      auto moving = motion_segmentation_->movingPoints(terrain_input);
      core::TerrainInput tracking_input;
      tracking_input.state = state;
      tracking_input.robot = modules_.robot;
      tracking_input.registered_scan = std::move(moving);
      terrain.dynamic_obstacles = dynamic_tracker_.update(tracking_input);
    } else {
      terrain.dynamic_obstacles = dynamic_tracker_.update(terrain_input);
    }
    core::PointCloudMap esdf;
    if (occupancy_mapper_) {
      terrain.volume = occupancy_mapper_->update(terrain_input);
      esdf = occupancy_mapper_->distanceSlice(state.pose.position.z() + .2);
    }
    auto surface = std::make_shared<const core::GridMap2D>(terrain.surface);
    auto scan = config_.debug_snapshot.empty()
                  ? core::PointCloudMap{}
                  : sampleDebugCloud(terrain_input.registered_scan);
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    // 计算期间若失定位或切换会话，拒绝迟到的旧地形结果。
    if (epoch != state_epoch_ || state.header.session != state_.header.session
        || state_.state != core::LocalizationState::kTracking) {
      return;
    }
    occupancy_ = terrain.volume;
    surface_ = std::move(surface);
    esdf_ = std::move(esdf);
    debug_scan_ = std::move(scan);
    terrain_ = std::move(terrain);
    ++terrain_epoch_;
  }

  void NavigationRuntime::decide() {
    core::NavigationState state;
    std::uint64_t epoch;
    {
      std::lock_guard<std::mutex> lock(snapshot_mutex_);
      state = state_;
      epoch = state_epoch_;
    }
    if (state.state != core::LocalizationState::kTracking) {
      return;
    }

    auto goal = modules_.decide(state);
    if (config_.web_goals && !config_.debug_snapshot.empty()) {
      const auto wall_ms =
          std::chrono::duration_cast<std::chrono::milliseconds>(
              std::chrono::system_clock::now().time_since_epoch())
              .count();
      const auto now_ns =
          std::chrono::duration_cast<std::chrono::nanoseconds>(
              std::chrono::steady_clock::now().time_since_epoch())
              .count();
      const auto requested = goal_mailbox_.poll(
          config_.debug_snapshot.string() + ".goal.json", state, wall_ms,
          now_ns);
      if (requested) {
        goal = *requested;
      }
    }
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    if (epoch != state_epoch_) {
      return;
    }
    // 任务几何变化必须更换任务编号，同一任务只允许刷新有效期。
    if (goal.task_id != goal_.task_id || goal.task != goal_.task
        || goal.header.frame != goal_.header.frame) {
      ++goal_epoch_;
      global_route_ = {};
      trajectory_ = {};
    }
    goal_ = std::move(goal);
    goal_status_ = goal_mailbox_.status();
  }

  bool NavigationRuntime::planningInput(core::PlanningInput& input) const {
    input = {state_, goal_, terrain_, modules_.robot, chassis_motion_};
    const auto now = state_.header.stamp_ns;
    return state_.state == core::LocalizationState::kTracking
        && goal_.task != core::NavigationTask::kHold
        && goal_.header.frame == state_.header.frame
        && goal_.header.stamp_ns <= now && goal_.valid_until_ns >= now
        && terrain_.status == core::DataStatus::kValid
        && terrain_.surface.valid_until_ns >= now;
  }

  void NavigationRuntime::planGlobal() {
    core::PlanningInput input;
    std::uint64_t state_epoch;
    std::uint64_t goal_epoch;
    {
      std::lock_guard<std::mutex> lock(snapshot_mutex_);
      if (!planningInput(input)) {
        return;
      }
      state_epoch = state_epoch_;
      goal_epoch = goal_epoch_;
    }

    auto route = modules_.planner->globalPlan(input);
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    if (state_epoch != state_epoch_ || goal_epoch != goal_epoch_) {
      return;
    }
    // 全局路线更新期间保留仍有效的局部轨迹，避免控制周期出现人为断流。
    global_route_ = std::move(route);
  }

  void NavigationRuntime::planLocal() {
    core::PlanningInput input;
    core::Trajectory route;
    std::uint64_t state_epoch;
    std::uint64_t goal_epoch;
    std::uint64_t terrain_epoch;
    {
      std::lock_guard<std::mutex> lock(snapshot_mutex_);
      if (!planningInput(input)) {
        return;
      }
      route = global_route_;
      // 全局到达后仍需按当前位姿和模式复核，刷新原地控制的有效期。
      if ((route.status != core::PlanStatus::kReady
           && route.status != core::PlanStatus::kArrived)
          || route.task_id != goal_.task_id
          || route.header.frame != state_.header.frame
          || route.header.stamp_ns > state_.header.stamp_ns
          || route.valid_until_ns < state_.header.stamp_ns) {
        return;
      }
      state_epoch = state_epoch_;
      goal_epoch = goal_epoch_;
      terrain_epoch = terrain_epoch_;
    }

    auto trajectory = modules_.local_planner->localPlan(input, route);
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    // 新任务、新定位会话或新地形都使本次局部计算的上下文失效。
    if (state_epoch != state_epoch_ || goal_epoch != goal_epoch_
        || terrain_epoch != terrain_epoch_) {
      return;
    }
    trajectory_ = std::move(trajectory);
  }

  core::ChassisCommand NavigationRuntime::control(core::Timestamp now,
                                                  double dt) {
    core::ControlInput input;
    core::NavigationGoal goal;
    {
      std::lock_guard<std::mutex> lock(snapshot_mutex_);
      input = {now,
               dt,
               state_,
               trajectory_,
               terrain_,
               modules_.robot,
               chassis_motion_,
               goal_.position_tolerance_m};
      goal = goal_;
    }

    const auto& state = input.state;
    const auto& trajectory = input.trajectory;
    const auto& terrain = input.terrain;

    core::ChassisCommand stop;
    stop.header.stamp_ns = now;
    stop.header.frame = core::Frame::kBase;
    if (!config_.autonomous || !std::isfinite(dt) || dt <= 0) {
      return stop;
    }

    const bool state_valid = state.state == core::LocalizationState::kTracking
                          && state.header.stamp_ns <= now
                          && state.valid_until_ns >= now;
    const bool goal_valid = goal.task != core::NavigationTask::kHold
                         && goal.header.stamp_ns <= now
                         && goal.valid_until_ns >= now
                         && goal.header.frame == state.header.frame;
    const bool terrain_valid = terrain.status == core::DataStatus::kValid
                            && terrain.surface.valid_until_ns >= now;
    if (!state_valid || !goal_valid || !terrain_valid) {
      return stop;
    }

    const bool trajectory_valid =
        (trajectory.status == core::PlanStatus::kReady
         || trajectory.status == core::PlanStatus::kArrived)
        && !trajectory.waypoints.empty() && trajectory.header.stamp_ns <= now
        && trajectory.valid_until_ns >= now;
    const bool trajectory_matches =
        trajectory.task_id == goal.task_id
        && trajectory.header.frame == state.header.frame
        && trajectory.terrain_session == terrain.surface.header.session
        && trajectory.terrain_sequence == terrain.surface.header.sequence;

    // 控制只接受当前任务、当前地形对应的轨迹，不能用旧轨迹跨版本执行。
    if (!trajectory_valid || !trajectory_matches) {
      return stop;
    }

    auto command = modules_.controller->control(input);

    if (command.status != core::DataStatus::kValid
        || command.header.frame != core::Frame::kBase
        || command.header.stamp_ns > now || command.valid_until_ns < now
        || !command.linear_velocity.allFinite()
        || !std::isfinite(command.yaw_rate_rps)) {
      return stop;
    }
    command.valid_until_ns = std::min(command.valid_until_ns,
                                      goal.valid_until_ns);
    return command;
  }

  bool NavigationRuntime::setChassisMotion(core::ChassisMotion motion) {
    if (!config_.autonomous || !motion.valid()) {
      return false;
    }
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    chassis_motion_ = motion;
    return true;
  }

  core::ChassisMotion NavigationRuntime::chassisMotion() const {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    return chassis_motion_;
  }

  double NavigationRuntime::controllerFrequency() const noexcept {
    return modules_.controller ? modules_.controller->getFreq() : 0;
  }

  std::size_t NavigationRuntime::workerCount() const noexcept {
    return config_.autonomous ? 8 : 1;
  }

  NavigationDebugSnapshot NavigationRuntime::debugSnapshot() const {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    NavigationDebugSnapshot result;
    result.state = state_;
    result.occupancy = occupancy_;
    result.surface = surface_;
    result.esdf = esdf_;
    result.goal = goal_;
    result.accepts_goals = config_.autonomous && config_.web_goals
                        && !config_.debug_snapshot.empty();
    result.goal_status = result.accepts_goals ? goal_status_ : "disabled";
    result.terrain_status = terrain_.status;
    result.dynamic_obstacles = terrain_.dynamic_obstacles;
    // 均匀抽样而非复制整幅地图，约束调试线程占锁时间与传输体积。
    result.map = sampleDebugCloud(map_);
    result.scan = debug_scan_;
    auto bounded = [](const core::Trajectory& source) {
      core::Trajectory output;
      output.header = source.header;
      output.status = source.status;
      output.recovering = source.recovering;
      output.task_id = source.task_id;
      output.valid_until_ns = source.valid_until_ns;
      output.translation = source.translation;
      output.goal_position = source.goal_position;
      const auto count = std::min<std::size_t>(2000, source.waypoints.size());
      for (std::size_t i = 0; i < count; ++i) {
        const auto index = count <= 1
                             ? 0
                             : i * (source.waypoints.size() - 1) / (count - 1);
        output.waypoints.push_back(source.waypoints[index]);
      }
      return output;
    };
    result.global_route = bounded(global_route_);
    result.trajectory = bounded(trajectory_);
    return result;
  }

  std::shared_ptr<const core::GridMap3D> NavigationRuntime::occupancySnapshot()
      const {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    return occupancy_;
  }

  void NavigationRuntime::saveMap() const {
    if (config_.mapping) {
      writeMap(config_.output_map, map_);
    }
  }
}  // namespace pure::app
