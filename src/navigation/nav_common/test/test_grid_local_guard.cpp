#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "nav_common/planner.hpp"

using namespace pure::core;
namespace {
  void check(bool value, const char* message) {
    if (!value) {
      throw std::runtime_error(message);
    }
  }

  PlanningInput fixture(TerrainType blocked_type, double target_x,
                        double target_y) {
    PlanningInput in;
    in.state.header = {1000000000, 1, 1, Frame::kMap};
    in.state.valid_until_ns = 2000000000;
    in.state.state = LocalizationState::kTracking;
    // 局部前视目标固定在起点前方 1 m，便于直接控制与障碍格角的距离。
    in.state.pose.position = {target_x - 1., target_y, 0};
    in.goal.header = in.state.header;
    in.goal.task_id = 7;
    in.goal.task = NavigationTask::kGoTo;
    in.goal.target.position = {target_x + 3., target_y, 0};
    in.goal.valid_until_ns = 10000000000;

    auto& g = in.terrain.surface;
    g.header = in.state.header;
    g.valid_until_ns = 2000000000;
    g.width = 40;
    g.height = 30;
    g.resolution_m = .2;
    TerrainCell cell;
    cell.type = TerrainType::kFlat;
    cell.support = GroundSupport::kSupported;
    cell.traversal = Traversability::kTraversable;
    cell.ground_z = 0;
    cell.normal = {0, 0, 1};
    cell.slope_rad = 0;
    cell.roughness_m = 0;
    cell.step_up_m = 0;
    cell.drop_down_m = 0;
    cell.clearance_m = 10;
    cell.confidence = 1;
    cell.traversal_cost = 0;
    cell.observed_ns = 1000000000;
    g.cells.assign(g.width * g.height, cell);
    const std::size_t blocked_col = 7;
    const std::size_t blocked_row = 7;
    auto& blocked = g.cells[blocked_row * g.width + blocked_col];
    blocked.type = blocked_type;
    blocked.traversal = Traversability::kBlocked;
    blocked.traversal_cost = 10;
    in.terrain.status = DataStatus::kValid;

    auto volume = std::make_shared<GridMap3D>();
    volume->header = in.state.header;
    volume->width = g.width;
    volume->height = g.height;
    volume->depth = 10;
    volume->resolution_m = .2;
    volume->cells.assign(volume->width * volume->height * volume->depth,
                         Occupancy::kFree);
    for (std::size_t z = 0; z < volume->depth; ++z) {
      volume->cells[(z * volume->height + blocked_row) * volume->width
                    + blocked_col] = Occupancy::kOccupied;
    }
    in.terrain.volume = volume;

    auto& r = in.robot;
    r.configured = true;
    r.length_m = .04;
    r.width_m = .04;
    r.height_m = .3;
    r.max_speed_mps = .6;
    r.max_yaw_rate_rps = 1;
    r.max_uphill_rad = .3;
    r.max_downhill_rad = .3;
    r.max_cross_slope_rad = .2;
    return in;
  }

  Trajectory directRoute(const PlanningInput& in) {
    Trajectory route;
    route.header = in.state.header;
    route.task_id = in.goal.task_id;
    route.terrain_sequence = in.terrain.surface.header.sequence;
    route.terrain_session = in.terrain.surface.header.session;
    route.valid_until_ns = in.goal.valid_until_ns;
    route.status = PlanStatus::kReady;
    TrajectoryPoint start;
    start.pose = in.state.pose;
    TrajectoryPoint goal;
    goal.pose = in.goal.target;
    route.waypoints = {start, goal};
    return route;
  }

  void runPlanner(const std::string& algorithm, TerrainType blocked_type,
                  double target_x, double target_y) {
    auto product =
        pure::planner::makeFactoryFor(algorithm)->createTypedProduct();
    product->init();
    auto& planner = dynamic_cast<IPlan&>(*product);
    auto in = fixture(blocked_type, target_x, target_y);
    const auto route = directRoute(in);
    const auto local = planner.localPlan(in, route);
    // 角点擦碰检查：旧实现把 .25 体素额外膨胀施加到单点足迹，导致
    // 实际机器人包络外的斜角单元被拒绝。修复后应能正常生成局部轨迹。
    check(local.status == PlanStatus::kReady && !local.waypoints.empty()
              && local.diagnostic.reason == PlanRejectReason::kNone,
          "guide corner graze must not reject a geometrically safe target");
  }

  void runCollisionCase(const std::string& algorithm,
                        TerrainType blocked_type) {
    auto product =
        pure::planner::makeFactoryFor(algorithm)->createTypedProduct();
    product->init();
    auto& planner = dynamic_cast<IPlan&>(*product);
    auto in = fixture(blocked_type, 1.385, 1.385);
    const auto route = directRoute(in);
    const auto local = planner.localPlan(in, route);
    check(local.status == PlanStatus::kUnsafe && local.waypoints.empty()
              && local.diagnostic.reason != PlanRejectReason::kNone,
          "real footprint collision must still be rejected with reason");
  }

  void runTerrainSlopeCase() {
    PlanningInput in;
    in.state.header = {1000000000, 1, 1, Frame::kMap};
    in.state.valid_until_ns = 2000000000;
    in.state.state = LocalizationState::kTracking;
    in.state.pose.position = {2.3, 1.3, 0};
    in.goal.header = in.state.header;
    in.goal.task_id = 7;
    in.goal.task = NavigationTask::kGoTo;
    in.goal.target.position = {6.3, 1.3, 0};
    in.goal.valid_until_ns = 10000000000;

    auto& g = in.terrain.surface;
    g.header = in.state.header;
    g.valid_until_ns = 2000000000;
    g.width = 40;
    g.height = 30;
    g.resolution_m = .2;
    TerrainCell cell;
    cell.type = TerrainType::kSlope;
    cell.support = GroundSupport::kSupported;
    cell.traversal = Traversability::kTraversable;
    cell.normal = {0, 0, 1};
    cell.slope_rad = .05;
    cell.roughness_m = 0;
    cell.step_up_m = 0;
    cell.drop_down_m = 0;
    cell.clearance_m = 10;
    cell.confidence = 1;
    cell.traversal_cost = 0;
    cell.observed_ns = 1000000000;
    g.cells.assign(g.width * g.height, cell);
    for (std::size_t y = 0; y < g.height; ++y) {
      for (std::size_t x = 0; x < g.width; ++x) {
        const double cx = g.origin.x + (x + .5) * g.resolution_m - 2.;
        double ground = 0.;
        if (cx > .5 && cx <= 1.5) {
          ground = -.02 * (cx - .5);
        } else if (cx > 1.5 && cx <= 2.1) {
          ground = -.02 + .04 * (cx - 1.5) / .6;
        }
        g.cells[y * g.width + x].ground_z = ground;
      }
    }
    in.terrain.status = DataStatus::kValid;

    auto volume = std::make_shared<GridMap3D>();
    volume->header = in.state.header;
    volume->width = g.width;
    volume->height = g.height;
    volume->depth = 20;
    volume->resolution_m = .2;
    volume->origin = {0, 0, -2};
    volume->cells.assign(volume->width * volume->height * volume->depth,
                         Occupancy::kOccupied);
    for (std::size_t y = 0; y < volume->height; ++y) {
      for (std::size_t x = 0; x < volume->width; ++x) {
        const auto& surface = g.cells[y * g.width + x];
        for (std::size_t z = 0; z < volume->depth; ++z) {
          const double top = volume->origin.z()
                           + (static_cast<double>(z) + 1.)
                                 * volume->resolution_m;
          if (top > surface.ground_z + 1e-6
              && top < surface.ground_z + surface.clearance_m) {
            volume->cells[(z * volume->height + y) * volume->width + x] =
                Occupancy::kFree;
          }
        }
      }
    }
    in.terrain.volume = volume;

    auto& r = in.robot;
    r.configured = true;
    r.length_m = .668;
    r.width_m = .668;
    r.height_m = .46;
    r.safety_margin_m = .1;
    r.max_speed_mps = .8;
    r.max_yaw_rate_rps = 1;
    r.max_uphill_rad = .3;
    r.max_downhill_rad = .3;
    r.max_cross_slope_rad = .3;

    for (const auto* algorithm :
         {"grid_esdf_ego", "grid_esdf_minco_opt", "grid_esdf_mppi"}) {
      auto product =
          pure::planner::makeFactoryFor(algorithm)->createTypedProduct();
      product->init();
      auto& planner = dynamic_cast<IPlan&>(*product);
      const auto route = directRoute(in);
      const auto local = planner.localPlan(in, route);
      check(local.status == PlanStatus::kReady && !local.waypoints.empty()
                && local.diagnostic.reason == PlanRejectReason::kNone,
            "slope footprint must use per-cell terrain height");
    }
  }
}  // namespace

int main(int argc, char** argv) {
  try {
    const std::string_view mode = argc > 1 ? argv[1] : "obstacle";
    if (mode == "terrain") {
      runTerrainSlopeCase();
      std::cout << "grid_local_guard (terrain): slope per-cell height accepted"
                << '\n';
      return 0;
    }
    const TerrainType blocked_type = mode == "slope" ? TerrainType::kSlope
                                                     : TerrainType::kObstacle;
    for (const auto* algorithm :
         {"grid_esdf_ego", "grid_esdf_minco_opt", "grid_esdf_mppi"}) {
      runPlanner(algorithm, blocked_type, 1.335, 1.335);
      runCollisionCase(algorithm, blocked_type);
    }
    std::cout << "grid_local_guard (" << mode
              << "): corner graze accepted, "
                 "real collision rejected\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
