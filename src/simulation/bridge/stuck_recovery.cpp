#include "stuck_recovery.hpp"

#include "navigation/nav_common/recovery.hpp"

namespace pure::simulation {
  namespace {
    using namespace core;
    using namespace navigation::detail;

    constexpr Timestamp kCellAge = 1000000000;
    constexpr Timestamp kConfirmStall = 600000000;
    constexpr Timestamp kNoRetreatProgress = 1500000000;
    constexpr Timestamp kMaxRetreatTime = 8000000000LL;
    constexpr double kMinProgressM = .02;
    constexpr double kMinRequestedSpeedMps = .05;
    constexpr double kMaxRetreatDistanceM = 1.;

    bool retreatClearOfMovingObstacles(const NavigationState& state,
                                       const TerrainMap& terrain,
                                       const RobotCapability& robot,
                                       Timestamp now) {
      // Reserve every possible chassis position over the controller's
      // minimum lookahead, including a command clipped at the exit point.
      constexpr Timestamp kHorizon = 300000000;
      Vec3d center = state.pose.position;
      center.z() += .5 * robot.height_m;
      const double body_radius =
          .5 * Vec3d(robot.length_m, robot.width_m, robot.height_m).norm()
          + robot.safety_margin_m + kRecoverySpeedMps * (kHorizon * 1e-9);
      for (const auto& obstacle : terrain.dynamic_obstacles) {
        if (obstacle.header.frame != state.header.frame
            || obstacle.header.session != state.header.session
            || obstacle.header.stamp_ns < now - kCellAge
            || obstacle.header.stamp_ns > now
            || obstacle.valid_until_ns < now + kHorizon
            || !obstacle.position.allFinite() || !obstacle.velocity.allFinite()
            || !std::isfinite(obstacle.radius_m) || obstacle.radius_m <= 0) {
          return false;
        }
        const Vec3d start = obstacle.position + obstacle.velocity
                          * ((now - obstacle.header.stamp_ns) * 1e-9);
        const Vec3d sweep = obstacle.velocity * (kHorizon * 1e-9);
        const double squared_length = sweep.squaredNorm();
        if (!start.allFinite() || !std::isfinite(squared_length)) {
          return false;
        }
        const double fraction =
            squared_length > 1e-12
                ? std::clamp((center - start).dot(sweep) / squared_length, 0., 1.)
                : 0.;
        if ((center - start - fraction * sweep).norm()
            <= body_radius + obstacle.radius_m) {
          return false;
        }
      }
      return true;
    }
  }  // namespace

  const char* recoveryPhaseName(RecoveryPhase phase) noexcept {
    switch (phase) {
      case RecoveryPhase::kTracking:
        return "tracking";
      case RecoveryPhase::kChecking:
        return "checking_stall";
      case RecoveryPhase::kBackingOff:
        return "backing_off";
      case RecoveryPhase::kReplanning:
        return "replanning";
      case RecoveryPhase::kBlocked:
        return "blocked";
    }
    return "unknown";
  }

  RecoveryUpdate StuckRecovery::update(
      Timestamp now, const NavigationState& state, const NavigationGoal& goal,
      const TerrainMap& terrain, const RobotCapability& robot,
      double previous_tracking_speed_mps) {
    using namespace navigation::detail;
    const auto& grid = terrain.surface;
    const auto& position = state.pose.position;
    if ((goal.task != NavigationTask::kGoTo
         && goal.task != NavigationTask::kReturnToSupply)
        || goal.header.frame != state.header.frame
        || goal.header.session != state.header.session
        || !fresh(goal.header, goal.valid_until_ns, now)
        || !poseValid(goal.target) || !std::isfinite(goal.position_tolerance_m)
        || goal.position_tolerance_m < 0) {
      *this = {};
      return {};
    }
    if (!last_state_ || task_id_ != goal.task_id
        || last_state_->session != state.header.session
        || last_state_->frame != state.header.frame) {
      *this = {};
    }
    if (!snapshotValid(state, terrain, robot, now)
        || grid.header.session != state.header.session
        || (last_state_ && last_state_->stamp_ns >= state.header.stamp_ns)) {
      return {phase_, {}, robot};
    }
    last_state_ = state.header;
    task_id_ = goal.task_id;

    // Match the default local planner's quarter-cell swept-volume padding.
    // Retreat a little further so its next plan starts outside that margin.
    auto planning_footprint = robot;
    planning_footprint.safety_margin_m += .25 * grid.resolution_m;
    const TerrainGuard guard(grid, planning_footprint, now, kCellAge);
    const bool overlapping = !guard.point(position.x(), position.y());
    auto footprint = planning_footprint;
    footprint.safety_margin_m += .25 * grid.resolution_m;
    const TerrainGuard retreat_guard(grid, footprint, now, kCellAge);
    const bool exit_clear = retreat_guard.point(position.x(), position.y());
    const auto stopped = [&] { return RecoveryUpdate{phase_, {}, footprint}; };

    if (phase_ == RecoveryPhase::kReplanning) {
      phase_ = RecoveryPhase::kTracking;
    }
    if (phase_ == RecoveryPhase::kBackingOff
        || phase_ == RecoveryPhase::kBlocked) {
      if (exit_clear) {
        phase_ = RecoveryPhase::kReplanning;
        return stopped();
      }
      if (phase_ == RecoveryPhase::kBlocked) {
        return stopped();
      }
    } else {
      const bool requested_near_obstacle =
          !exit_clear && previous_tracking_speed_mps >= kMinRequestedSpeedMps
          && (goal.target.position - position).head<2>().norm()
                 > goal.position_tolerance_m;
      if (!overlapping && !requested_near_obstacle) {
        phase_ = RecoveryPhase::kTracking;
        return stopped();
      }
      if (phase_ != RecoveryPhase::kChecking
          || (position - progress_.position).head<2>().norm() >= kMinProgressM) {
        phase_ = RecoveryPhase::kChecking;
        progress_ = {now, position};
      }
      if (now - progress_.time < kConfirmStall) {
        return stopped();
      }
      phase_ = RecoveryPhase::kBackingOff;
      attempt_ = progress_ = {now, position};
    }

    const auto exit = recoveryExit(grid, footprint, now, kCellAge, position);
    const double budget = kMaxRetreatDistanceM
                        - (position - attempt_.position).head<2>().norm();
    if (!exit || (*exit - position).head<2>().norm() > budget
        || now - attempt_.time >= kMaxRetreatTime) {
      phase_ = RecoveryPhase::kBlocked;
      return stopped();
    }
    const Vec3d direction = (*exit - position).normalized();
    if ((position - progress_.position).dot(direction) >= kMinProgressM) {
      progress_ = {now, position};
    }
    if (now - progress_.time >= kNoRetreatProgress) {
      phase_ = RecoveryPhase::kBlocked;
      return stopped();
    }
    if (!retreatClearOfMovingObstacles(state, terrain, footprint, now)) {
      return stopped();
    }

    Trajectory trajectory;
    trajectory.header = state.header;
    trajectory.task_id = goal.task_id;
    trajectory.terrain_sequence = grid.header.sequence;
    trajectory.terrain_session = grid.header.session;
    trajectory.valid_until_ns = std::min(
        {goal.valid_until_ns, grid.valid_until_ns, state.valid_until_ns});
    trajectory.recovering = true;
    trajectory.status = PlanStatus::kReady;
    TrajectoryPoint start, finish;
    start.pose = state.pose;
    finish.pose = start.pose;
    finish.pose.position = *exit;
    finish.time_from_start_s =
        (*exit - position).norm()
        / std::min(kRecoverySpeedMps, robot.max_speed_mps);
    trajectory.waypoints = {start, finish};
    return {phase_, std::move(trajectory), footprint};
  }
}  // namespace pure::simulation
