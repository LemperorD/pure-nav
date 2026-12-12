#include <chrono>
#include <iostream>
#include <stdexcept>
#include <string_view>

#include "grid_esdf/grid_esdf.hpp"
#include "minco/minco.hpp"
#include "nav_common/controller.hpp"
#include "nav_common/planner.hpp"

using namespace pure::core;
namespace {
  void check(bool value, const char* message) {
    if (!value) {
      throw std::runtime_error(message);
    }
  }
  PlanningInput fixture() {
    PlanningInput in;
    in.state.header = {1000000000, 1, 1, Frame::kMap};
    in.state.valid_until_ns = 2000000000;
    in.state.state = LocalizationState::kTracking;
    in.state.pose.position = {1.05, 2.05, 0};
    in.goal.header = in.state.header;
    in.goal.task_id = 7;
    in.goal.task = NavigationTask::kGoTo;
    in.goal.target.position = {4.05, 2.05, 0};
    in.goal.valid_until_ns = 10000000000;
    auto& g = in.terrain.surface;
    g.header = in.state.header;
    g.valid_until_ns = 2000000000;
    g.width = 60;
    g.height = 50;
    g.resolution_m = .1;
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
    in.terrain.status = DataStatus::kValid;
    auto v = std::make_shared<GridMap3D>();
    v->header = in.state.header;
    v->width = g.width;
    v->height = g.height;
    v->depth = 10;
    v->resolution_m = .1;
    v->cells.assign(30000, Occupancy::kFree);
    in.terrain.volume = v;
    auto& r = in.robot;
    r.configured = true;
    r.length_m = .2;
    r.width_m = .2;
    r.height_m = .3;
    r.max_speed_mps = .6;
    r.max_yaw_rate_rps = 1;
    r.max_uphill_rad = .3;
    r.max_downhill_rad = .3;
    r.max_cross_slope_rad = .2;
    return in;
  }

  void checkMincoPolynomial() {
    const Vec3d start(1., 2., 0.);
    const Vec3d delta(.24, .12, 0.);
    // The rest-to-rest quintic crosses its spatial midpoint at half time.
    // Adding that midpoint as a knot leaves the minimum-jerk solution intact.
    const auto samples = pure::planner::detail::sampleMinco(
        {start, start + .5 * delta, start + delta}, Vec3d::Zero(), 1., 2., .02);
    check(samples.size() > 3, "MINCO quintic samples");
    check((samples.back().pose.position - start - delta).norm() < 1e-9,
          "MINCO end position");
    const double duration = samples.back().time_from_start_s;
    check(duration > delta.norm() && duration < 2., "MINCO speed retiming");
    for (const auto& p : samples) {
      const double u = p.time_from_start_s / duration;
      const double progress = u * u * u * (10. + u * (-15. + 6. * u));
      const double rate = 30. * u * u * (1. - u) * (1. - u) / duration;
      check((p.pose.position - start - progress * delta).norm() < 1e-9,
            "minimum-jerk position across knots");
      check((p.linear_velocity - rate * delta).norm() < 1e-9,
            "minimum-jerk velocity across knots");
    }
  }

  void checkNeuPanControl(IPlan& planner, const PlanningInput& in,
                          const Trajectory& route, const Trajectory& local) {
    check(local.goal_position
              && local.goal_position->isApprox(in.goal.target.position),
          "NeuPAN carries the task goal beyond its prediction horizon");
    const auto& velocity = local.waypoints.front().linear_velocity;
    const ChassisMotion spin{ChassisMotionMode::kSpin, -.06};

    // 全局规划更新较慢。进入位置容差和切回普通模式时都要复核缓存的结论。
    auto near_goal = in;
    near_goal.state.header.stamp_ns += 80000000;
    near_goal.state.pose.position = in.goal.target.position - Vec3d(.06, 0, 0);
    near_goal.state.pose.orientation = Eigen::AngleAxisd(-.5, Vec3d::UnitZ());
    near_goal.motion = spin;
    const auto arrived = planner.localPlan(near_goal, route);
    const auto spin_route = planner.globalPlan(near_goal);
    check(spin_route.status == PlanStatus::kArrived
              && arrived.status == PlanStatus::kArrived,
          "spin accepts position alone even with a cached ready route");
    auto guarded = near_goal;
    DynamicObstacle obstacle;
    obstacle.header = guarded.state.header;
    obstacle.radius_m = .1;
    obstacle.position = {1., 1., .15};
    obstacle.valid_until_ns = obstacle.header.stamp_ns + 50000000;
    guarded.terrain.dynamic_obstacles = {obstacle};
    const auto short_hold = planner.localPlan(guarded, spin_route);
    check(short_hold.status == PlanStatus::kArrived
              && short_hold.valid_until_ns == obstacle.valid_until_ns,
          "spin hold cannot outlive obstacle prediction");
    guarded.terrain.dynamic_obstacles[0].position = guarded.state.pose.position;
    check(planner.localPlan(guarded, spin_route).status == PlanStatus::kUnsafe,
          "spin cannot ignore a collision at the goal");
    near_goal.motion = {};
    const auto align = planner.localPlan(near_goal, spin_route);
    check(planner.globalPlan(near_goal).status == PlanStatus::kReady
              && align.status == PlanStatus::kReady
              && align.waypoints.size() == 1
              && align.waypoints.front().pose.orientation.isApprox(
                  in.goal.target.orientation),
          "normal mode rechecks heading after spin arrival");

    for (const auto* name : {"omni_pid", "mpc"}) {
      auto product =
          pure::controller::makeFactoryFor(name)->createTypedProduct();
      product->init();
      auto& controller = dynamic_cast<IControl&>(*product);
      ControlInput input{in.state.header.stamp_ns,
                         .02,
                         in.state,
                         local,
                         in.terrain,
                         in.robot,
                         {},
                         in.goal.position_tolerance_m};
      // 首个 100 ms 区间内连续切换模式。用每次实测姿态还原地图系速度。
      const auto step = [&](double yaw, ChassisMotion motion) {
        input.motion = motion;
        input.state.header.stamp_ns = input.now_ns;
        input.state.pose.orientation = Eigen::AngleAxisd(yaw, Vec3d::UnitZ());
        const auto command = controller.control(input);
        check(command.status == DataStatus::kValid
                  && command.header.frame == Frame::kBase
                  && command.valid_until_ns > input.now_ns,
              "NeuPAN valid body command");
        const Vec3d world = input.state.pose.orientation
                          * command.linear_velocity;
        check((world - velocity).norm() < 1e-9,
              "controller preserves the first NeuPAN velocity");
        input.now_ns += 20000000;
        return command.yaw_rate_rps;
      };
      check(step(.35, {}) > 0, "normal mode turns toward the path normal");
      step(1.5, spin);
      check(std::abs(step(-2., spin) - spin.spin_rate_rps) < 1e-9,
            "spin follows the requested signed rate");
      check(step(.35, {}) > 0, "normal mode resumes while moving");

      input.state = near_goal.state;
      input.trajectory = arrived;
      input.motion = spin;
      const auto stopped = controller.control(input);
      check(stopped.status == DataStatus::kValid
                && stopped.linear_velocity.isZero() && stopped.yaw_rate_rps < 0,
            "spin continues without translation at goal");
      input.now_ns += 20000000;
      input.trajectory = align;
      input.motion = {};
      const auto turning = controller.control(input);
      check(turning.status == DataStatus::kValid
                && turning.linear_velocity.isZero() && turning.yaw_rate_rps > 0,
            "normal mode aligns the task heading in place");
    }
  }
}  // namespace
int main(int argc, char** argv) {
  try {
    const bool minco = argc > 1 && std::string_view(argv[1]) == "minco";
    const bool neupan = argc > 1 && std::string_view(argv[1]) == "neupan";
    if (minco) {
      checkMincoPolynomial();
    }
    std::vector<unsigned char> costs(25, 0);
    costs[12] = 254;
    const auto d = pure::perception::signedDistance2D(costs, 5, 5, .2, 253);
    check(std::abs(d[0] - std::sqrt(8.) * .2) < 1e-6,
          "Euclidean diagonal distance");
    check(d[12] < 0 && std::abs(d[13] - .2) < 1e-6, "signed metric distance");
    const char* algorithm = neupan ? "grid_esdf_neupan"
                          : minco  ? "grid_esdf_minco"
                                   : "grid_esdf_ego";
    auto product =
        pure::planner::makeFactoryFor(algorithm)->createTypedProduct();
    product->init();
    auto& planner = dynamic_cast<IPlan&>(*product);
    auto in = fixture();
    if (minco) {
      in.state.linear_velocity = {.2, .05, 0.};
    }
    auto route = planner.globalPlan(in);
    check(route.status == PlanStatus::kReady, "default global planner");
    check(route.translation == TranslationMode::kTrackTrajectory,
          "global route does not issue velocity commands");
    auto local = planner.localPlan(in, route);
    check(local.status == PlanStatus::kReady && local.waypoints.size() > 2,
          "sampled local path");
    check(local.translation
              == (neupan ? TranslationMode::kTimedVelocity
                         : TranslationMode::kTrackTrajectory),
          "only NeuPAN issues timed velocity commands");
    check(local.waypoints.back().time_from_start_s <= 2.,
          "bounded local horizon");
    check(
        (local.waypoints.front().pose.position - in.state.pose.position).norm()
            < 1e-9,
        "exact start");
    if (minco) {
      check((local.waypoints.front().linear_velocity - in.state.linear_velocity)
                    .norm()
                < 1e-9,
            "MINCO carries measured initial velocity");
      for (std::size_t i = 1; i < local.waypoints.size(); ++i) {
        const auto& prev = local.waypoints[i - 1];
        const auto& point = local.waypoints[i];
        check(point.time_from_start_s > prev.time_from_start_s,
              "MINCO times strictly increase");
        check(point.linear_velocity.norm() <= .5 + 1e-9,
              "MINCO planar speed limit");
        check((point.pose.position - prev.pose.position).norm() <= .025 + 1e-9,
              "MINCO collision sample spacing");
      }
      in.state.linear_velocity.setZero();
    }
    if (neupan) {
      auto turn = fixture();
      turn.goal.target.position = turn.state.pose.position;
      turn.goal.target.orientation = Eigen::AngleAxisd(.5, Vec3d::UnitZ());
      auto turning = planner.localPlan(turn, planner.globalPlan(turn));
      check(turning.status == PlanStatus::kReady
                && turning.waypoints.size() == 1
                && turning.waypoints[0].linear_velocity.isZero()
                && turning.waypoints[0].pose.orientation.isApprox(
                    turn.goal.target.orientation),
            "NeuPAN heading-only goal");
      check(local.waypoints.size() == 11
                && local.waypoints.back().pose.position.x() > 1.3,
            "NeuPAN progress");
      for (size_t i = 0; i < local.waypoints.size(); ++i) {
        const auto& p = local.waypoints[i];
        check(std::abs(p.time_from_start_s - .1 * i) < 1e-8
                  && p.linear_velocity.norm() <= .500001,
              "NeuPAN timing and speed");
      }
      check(local.waypoints.front().linear_velocity.x() > .1,
            "NeuPAN reference velocity");
      checkNeuPanControl(planner, in, route, local);
    }
    auto obstacle_volume = std::make_shared<GridMap3D>(*in.terrain.volume);
    for (int z = 0; z < 5; ++z) {
      for (int y = 18; y <= 22; ++y) {
        obstacle_volume->cells[(z * 50 + y) * 60 + 15] = Occupancy::kOccupied;
      }
    }
    in.terrain.volume = obstacle_volume;
    local = planner.localPlan(in, route);
    if (neupan && local.status != PlanStatus::kReady) {
      check(local.status == PlanStatus::kUnsafe && local.waypoints.empty(),
            "blocked prediction must stop");
    } else {
      check(local.status == PlanStatus::kReady, "3D-only obstacle detour");
      bool detoured = false;
      for (const auto& p : local.waypoints) {
        detoured = detoured
                || std::abs(p.pose.position.y() - 2.05) > (neupan ? .05 : .25);
      }
      check(detoured, "3D obstacle changes local geometry");
    }
    in.terrain.volume.reset();
    check(planner.localPlan(in, route).status == PlanStatus::kUnsafe,
          "missing volume fails closed");
    in = fixture();
    auto volume = std::make_shared<GridMap3D>(*in.terrain.volume);
    volume->header.session = 2;
    in.terrain.volume = volume;
    check(planner.localPlan(in, route).status == PlanStatus::kUnsafe,
          "wrong volume session");
    volume->header = in.state.header;
    // A low ceiling exists only in 3D: global 2D route stays ready, local
    // stops.
    for (int y = 0; y < 50; ++y) {
      for (int x = 0; x < 60; ++x) {
        volume->cells[(2 * 50 + y) * 60 + x] = Occupancy::kOccupied;
      }
    }
    check(planner.globalPlan(in).status == PlanStatus::kReady,
          "global stays 2D");
    check(planner.localPlan(in, route).status == PlanStatus::kUnsafe,
          "3D ceiling rejection");
    volume->cells.assign(30000, Occupancy::kUnknown);
    check(planner.localPlan(in, route).status == PlanStatus::kUnsafe,
          "unknown not free");
    in = fixture();
    DynamicObstacle obstacle;
    obstacle.header = in.state.header;
    obstacle.position = {1.8, 1.0, .2};
    obstacle.velocity = {0, 1, 0};
    obstacle.radius_m = .2;
    obstacle.valid_until_ns = 4000000000;
    in.terrain.dynamic_obstacles = {obstacle};
    local = planner.localPlan(in, route);
    check(local.status != PlanStatus::kReady,
          "crossing sweep blocks short route");
    obstacle.position = {4.5, 4., .2};
    obstacle.velocity.setZero();
    in.terrain.dynamic_obstacles = {obstacle};
    check(planner.localPlan(in, route).status == PlanStatus::kReady,
          "distant dynamic obstacle");
    in.terrain.dynamic_obstacles[0].valid_until_ns = in.state.header.stamp_ns;
    check(planner.localPlan(in, route).status == PlanStatus::kUnsafe,
          "expired dynamic evidence");

    auto at_goal = fixture();
    at_goal.goal.target.position = at_goal.state.pose.position
                                 + Vec3d(.06, 0, 0);
    const auto reached = planner.globalPlan(at_goal);
    check(reached.status == PlanStatus::kArrived, "global arrival tolerance");
    const auto stop = planner.localPlan(at_goal, reached);
    check(stop.status == PlanStatus::kArrived && stop.waypoints.size() == 1
              && stop.waypoints.front().pose.position
                     == at_goal.state.pose.position
              && stop.waypoints.front().linear_velocity.isZero(),
          "arrived local planner must hold the measured pose");
    at_goal.state.pose.position.x() -= .3;
    check(planner.localPlan(at_goal, reached).status == PlanStatus::kReady,
          "local planner must recheck cached arrival after the chassis moves");

    // Deterministic moving-obstacle simulation, including stop and recovery.
    int ready = 0, stopped = 0;
    const auto begin = std::chrono::steady_clock::now();
    for (int tick = 0; tick < 80; ++tick) {
      in = fixture();
      obstacle.header = in.state.header;
      obstacle.position = {1.8, .5 + tick * .05, .2};
      obstacle.velocity = {0, 1, 0};
      obstacle.valid_until_ns = 4000000000;
      in.terrain.dynamic_obstacles = {obstacle};
      local = planner.localPlan(in, route);
      if (local.status != PlanStatus::kReady) {
        ++stopped;
        continue;
      }
      ++ready;
      for (const auto& p : local.waypoints) {
        const auto center = p.pose.position + Vec3d(0, 0, .15);
        const Vec3d predicted = obstacle.position
                              + p.time_from_start_s * obstacle.velocity;
        check((center - predicted).norm() > .2 + .5 * std::sqrt(.17),
              "moving-object collision");
      }
    }
    check(ready > 0 && stopped > 0, "crossing simulation stops and resumes");
    const double ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - begin)
                          .count()
                    / 80.;
    std::cout << algorithm
              << ": 2D ESDF, 3D ceiling/unknown, dynamic crossing "
                 "passed; mean local ms="
              << ms << '\n';
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
