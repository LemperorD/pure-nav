#include "simulation/bridge/stuck_recovery.hpp"
#include "test_check.hpp"

namespace {
  using namespace pure;
  using simulation::RecoveryPhase;

  struct Fixture {
    simulation::StuckRecovery recovery;
    core::NavigationState state;
    core::NavigationGoal goal;
    core::TerrainMap terrain;
    core::RobotCapability robot;

    Fixture() {
      state.state = core::LocalizationState::kTracking;
      goal.task = core::NavigationTask::kGoTo;
      goal.task_id = 1;
      goal.target.position.x() = -1.;
      robot.configured = true;
      robot.length_m = .5;
      robot.width_m = .4;
      robot.height_m = .3;
      robot.safety_margin_m = .1;
      robot.max_speed_mps = .8;
      robot.max_yaw_rate_rps = 1.;
      terrain.status = core::DataStatus::kValid;
      auto& grid = terrain.surface;
      grid.width = grid.height = 60;
      grid.resolution_m = .1;
      grid.origin = {-3, -3};
      grid.cells.resize(grid.width * grid.height);
      for (std::size_t y = 0; y < grid.height; ++y) {
        for (std::size_t x = 0; x < grid.width; ++x) {
          auto& cell = grid.cells[y * grid.width + x];
          cell.type = x >= 38 ? core::TerrainType::kObstacle
                              : core::TerrainType::kFlat;
          cell.traversal = x >= 38 ? core::Traversability::kBlocked
                                   : core::Traversability::kTraversable;
          cell.support = core::GroundSupport::kSupported;
          cell.ground_z = 0;
          cell.normal = core::Vec3d::UnitZ();
          cell.slope_rad = cell.roughness_m = 0;
          cell.step_up_m = cell.drop_down_m = 0;
          cell.clearance_m = 2.;
          cell.confidence = 1.;
          cell.traversal_cost = 0.;
        }
      }
    }

    simulation::RecoveryUpdate tick(core::Timestamp ms, double x,
                                    double last_speed = 0.) {
      const auto now = ms * 1000000;
      auto& grid = terrain.surface;
      state.pose.position = {x, .05, 0};
      state.header = {now, ++sequence, 1, core::Frame::kMap};
      grid.header = goal.header = state.header;
      state.valid_until_ns = goal.valid_until_ns = now + 300000000;
      grid.valid_until_ns = now + 500000000;
      for (auto& cell : grid.cells) {
        cell.observed_ns = now;
      }
      return recovery.update(now, state, goal, terrain, robot, last_speed);
    }

  private:
    std::uint64_t sequence{0};
  };

  void backsAlongWallNormalAndReplans() {
    Fixture f;
    CHECK(f.tick(100, -.5, .3).phase == RecoveryPhase::kTracking);
    CHECK(f.tick(200, .62).phase == RecoveryPhase::kChecking);
    CHECK(f.tick(799, .62).phase == RecoveryPhase::kChecking);
    const auto retreat = f.tick(800, .62);
    CHECK(retreat.phase == RecoveryPhase::kBackingOff);
    CHECK(retreat.trajectory.recovering);
    CHECK(retreat.trajectory.terrain_sequence == f.terrain.surface.header.sequence);
    CHECK(retreat.trajectory.task_id == f.goal.task_id);
    CHECK(retreat.trajectory.waypoints.size() == 2);
    const auto& exit = retreat.trajectory.waypoints.back().pose.position;
    CHECK(exit.x() < .34);
    CHECK_NEAR(exit.y(), .05, .02);
    CHECK(f.tick(1100, .59).phase == RecoveryPhase::kBackingOff);
    CHECK(f.tick(1700, .51).phase == RecoveryPhase::kBackingOff);
    CHECK(f.tick(2400, .42).phase == RecoveryPhase::kBackingOff);
    const auto replan = f.tick(3100, .32);
    CHECK(replan.phase == RecoveryPhase::kReplanning);
    CHECK(replan.trajectory.waypoints.empty());
    CHECK(f.tick(3120, .32).phase == RecoveryPhase::kTracking);
  }

  void checksMotionDemandAndDisplacement() {
    Fixture f;
    CHECK(f.tick(100, .34).phase == RecoveryPhase::kTracking);
    CHECK(f.tick(200, .34, .2).phase == RecoveryPhase::kChecking);
    CHECK(f.tick(800, .34, .2).phase == RecoveryPhase::kBackingOff);

    Fixture moving;
    CHECK(moving.tick(100, .65).phase == RecoveryPhase::kChecking);
    CHECK(moving.tick(400, .60).phase == RecoveryPhase::kChecking);
    CHECK(moving.tick(700, .55).phase == RecoveryPhase::kChecking);
    CHECK(moving.tick(1000, .50).phase == RecoveryPhase::kChecking);
  }

  void stopsWhenPushMakesNoProgress() {
    Fixture f;
    CHECK(f.tick(100, .62).phase == RecoveryPhase::kChecking);
    CHECK(f.tick(700, .62).phase == RecoveryPhase::kBackingOff);
    const auto blocked = f.tick(2200, .62);
    CHECK(blocked.phase == RecoveryPhase::kBlocked);
    CHECK(blocked.trajectory.waypoints.empty());
    CHECK(f.tick(2500, .62, .2).phase == RecoveryPhase::kBlocked);
    ++f.goal.task_id;
    CHECK(f.tick(2600, .62).phase == RecoveryPhase::kChecking);
    f.goal.task = core::NavigationTask::kHold;
    CHECK(f.tick(2700, .62).phase == RecoveryPhase::kTracking);
  }

  void refusesUnsafeTerrainAndMovingObstacles() {
    Fixture hole;
    hole.terrain.surface.cells[30 * 60 + 36].type = core::TerrainType::kHole;
    CHECK(hole.tick(100, .62).phase == RecoveryPhase::kChecking);
    CHECK(hole.tick(700, .62).phase == RecoveryPhase::kBlocked);

    Fixture f;
    CHECK(f.tick(100, .62).phase == RecoveryPhase::kChecking);
    f.terrain.dynamic_obstacles.push_back(
        {{700000000, 1, 1, core::Frame::kMap}, {.1, .05, .15},
         {.6, 0, 0}, .05, 1500000000});
    const auto paused = f.tick(700, .62);
    CHECK(paused.phase == RecoveryPhase::kBackingOff);
    CHECK(paused.trajectory.waypoints.empty());
    f.terrain.dynamic_obstacles.clear();
    CHECK(f.tick(800, .62).trajectory.recovering);

    f.terrain.status = core::DataStatus::kInvalid;
    CHECK(f.tick(900, .62).trajectory.waypoints.empty());
    f.terrain.status = core::DataStatus::kValid;
    CHECK(f.tick(1000, .62).trajectory.recovering);
    f.goal.task = core::NavigationTask::kHold;
    CHECK(f.tick(1100, .62).trajectory.waypoints.empty());
  }
}  // namespace

int main() {
  pure_nav_test::run("Outward retreat and replan", backsAlongWallNormalAndReplans);
  pure_nav_test::run("Stall confirmation", checksMotionDemandAndDisplacement);
  pure_nav_test::run("Blocked recovery latch", stopsWhenPushMakesNoProgress);
  pure_nav_test::run("Unsafe recovery input", refusesUnsafeTerrainAndMovingObstacles);
  return pure_nav_test::summary();
}
