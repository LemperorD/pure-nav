#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>

#include "nav_common/controller.hpp"
#include "nav_common/planner.hpp"

using namespace pure::core;
#define CHECK(expr)                                     \
  do {                                                  \
    if (!(expr))                                        \
      throw std::runtime_error("check failed: " #expr); \
  } while (false)
template <class F>
void throws(F f) {
  bool caught = false;
  try {
    f();
  } catch (const std::exception&) {
    caught = true;
  }
  CHECK(caught);
}
PlanningInput fixture() {
  PlanningInput in;
  in.state.header = {1000000000, 1, 1, Frame::kMap};
  in.state.valid_until_ns = 2000000000;
  in.state.state = LocalizationState::kTracking;
  in.state.pose.position = {1.05, 1.05, 0};
  in.goal.header = in.state.header;
  in.goal.task_id = 42;
  in.goal.task = NavigationTask::kGoTo;
  in.goal.target.position = {3.05, 3.05, 0};
  in.goal.valid_until_ns = 2000000000;
  auto& g = in.terrain.surface;
  g.header = in.state.header;
  g.valid_until_ns = 2000000000;
  g.width = 50;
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
  cell.clearance_m = std::numeric_limits<double>::infinity();
  cell.confidence = 1;
  cell.traversal_cost = 0;
  cell.observed_ns = 1000000000;
  g.cells.assign(g.width * g.height, cell);
  in.terrain.status = DataStatus::kValid;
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

void checkPct() {
  auto product = pure::planner::makeFactoryFor("pct")->createTypedProduct();
  product->init();
  auto& planner = dynamic_cast<IPlan&>(*product);
  auto in = fixture();
  auto& g = in.terrain.surface;
  CHECK(planner.globalPlan(in).status == PlanStatus::kUnsafe);

  auto volume = std::make_shared<GridMap3D>();
  in.terrain.volume = volume;
  volume->header = g.header;
  volume->width = g.width;
  volume->height = g.height;
  volume->depth = 14;
  volume->resolution_m = g.resolution_m;
  volume->origin.z() = -.1;
  const auto plane = g.cells.size();
  volume->cells.assign(plane * volume->depth, Occupancy::kFree);
  std::fill_n(volume->cells.begin(), plane, Occupancy::kOccupied);

  // 足底和射线测量允许存在车体能力以内的偏差。
  in.robot.max_step_up_m = .05;
  in.state.pose.position.z() = -.026;
  CHECK(planner.globalPlan(in).status == PlanStatus::kReady);
  in.state.pose.position.z() = -.06;
  CHECK(planner.globalPlan(in).status == PlanStatus::kUnsafe);
  in.state.pose.position.z() = 0;
  volume->header.session++;
  CHECK(planner.globalPlan(in).status == PlanStatus::kUnsafe);
  volume->header = g.header;

  // 半格偏移时端点跨两个体素，两列都必须有证据。
  volume->origin.x() = .05;
  CHECK(planner.globalPlan(in).status == PlanStatus::kReady);
  volume->cells[plane + 10 * g.width + 9] = Occupancy::kUnknown;
  CHECK(planner.globalPlan(in).status == PlanStatus::kUnsafe);
  volume->cells[plane + 10 * g.width + 9] = Occupancy::kFree;
  volume->origin.x() = 0;
  volume->resolution_m = .05;
  CHECK(planner.globalPlan(in).status == PlanStatus::kUnsafe);
  volume->resolution_m = g.resolution_m;
  // 地表仍显示平地，体素中的低梁与未知列都必须阻断直行。
  for (const auto evidence : {Occupancy::kOccupied, Occupancy::kUnknown}) {
    for (std::size_t y = 0; y < g.height; ++y) {
      volume->cells[3 * plane + y * g.width + 20] = evidence;
    }
    CHECK(planner.globalPlan(in).status == PlanStatus::kUnreachable);
  }
  std::fill(volume->cells.begin() + plane, volume->cells.end(),
            Occupancy::kFree);
  // 楼板覆盖北半区。起终点 XY 完全重叠，必须先向南走出楼板，
  // 再经东侧六级台阶上楼，最后从上层返回起点正上方。
  in.state.pose.position = {1.05, 2.55, 0};
  in.goal.target.position = {1.05, 2.55, .6};
  in.robot.length_m = in.robot.width_m = .04;
  in.robot.max_step_up_m = in.robot.max_drop_down_m = .1;
  for (int y = 20; y < 50; ++y) {
    for (int x = 0; x < 50; ++x) {
      volume->cells[6 * plane + y * g.width + x] = Occupancy::kOccupied;
    }
  }
  CHECK(planner.globalPlan(in).status == PlanStatus::kUnreachable);
  for (int y = 0; y < 20; ++y) {
    for (int x = 16; x < 50; ++x) {
      for (int z = 1; z <= std::min(6, x - 15); ++z) {
        volume->cells[z * plane + y * g.width + x] = Occupancy::kOccupied;
      }
    }
  }
  auto route = planner.globalPlan(in);
  CHECK(route.status == PlanStatus::kReady);
  CHECK(route.waypoints.front().pose.position == in.state.pose.position);
  CHECK(route.waypoints.back().pose.position == in.goal.target.position);
  bool used_stairs = false;
  for (std::size_t i = 1; i < route.waypoints.size(); ++i) {
    const auto& prev = route.waypoints[i - 1];
    const auto& next = route.waypoints[i];
    CHECK(next.time_from_start_s > prev.time_from_start_s);
    CHECK(std::abs(next.pose.position.z() - prev.pose.position.z()) <= .100001);
    if (next.pose.position.y() < 2 && next.pose.position.z() > .25) {
      used_stairs = true;
    }
  }
  CHECK(used_stairs);
  CHECK(planner.localPlan(in, route).diagnostic.reason
        == PlanRejectReason::kInvalidRoute);
  in.robot.max_step_up_m = .05;
  CHECK(planner.globalPlan(in).status == PlanStatus::kUnreachable);
  volume->cells.pop_back();
  CHECK(planner.globalPlan(in).status == PlanStatus::kUnsafe);
}

void checkTimedVelocity(IControl& controller, const PlanningInput& in) {
  controller.init();
  const Timestamp start = in.state.header.stamp_ns;
  ControlInput input{start, .02, in.state, {}, in.terrain, in.robot};
  auto& route = input.trajectory;
  route.header = in.state.header;
  route.task_id = in.goal.task_id;
  route.terrain_session = in.terrain.surface.header.session;
  route.terrain_sequence = in.terrain.surface.header.sequence;
  route.valid_until_ns = in.state.valid_until_ns;
  route.status = PlanStatus::kReady;
  route.translation = TranslationMode::kTimedVelocity;
  route.goal_position = in.goal.target.position;
  // 预测末点落在位置容差内，但实际任务还很远。速度有意与位置差分不同。
  for (int i = 0; i <= 3; ++i) {
    TrajectoryPoint point;
    point.pose = in.state.pose;
    point.pose.position.x() += .02 * i;
    point.time_from_start_s = .1 * i;
    route.waypoints.push_back(point);
  }
  route.waypoints[0].linear_velocity = {.18, -.12, 0};
  route.waypoints[1].linear_velocity = {-.08, .21, 0};
  input.motion = {ChassisMotionMode::kSpin, .5};
  for (int tick = 0; tick < 15; ++tick) {
    input.now_ns = start + tick * 20000000;
    input.state.pose.orientation = Eigen::AngleAxisd(tick * std::acos(-1.) / 2,
                                                     Vec3d::UnitZ());
    const auto cmd = controller.control(input);
    const auto& v = route.waypoints[tick / 5].linear_velocity;
    CHECK(cmd.status == DataStatus::kValid && cmd.yaw_rate_rps > 0);
    CHECK((input.state.pose.orientation * cmd.linear_velocity - v).norm()
          < 1e-9);
    CHECK(cmd.valid_until_ns == start + (tick / 5 + 1) * 100000000);
  }
  const auto rejects = [&](ControlInput bad) {
    controller.init();
    const auto stop = controller.control(bad);
    CHECK(stop.status != DataStatus::kValid && stop.linear_velocity.isZero()
          && stop.yaw_rate_rps == 0 && stop.valid_until_ns == 0);
  };
  // 即使轨迹还有效，末点以后也不能重复末条指令。
  input.now_ns = start + 300000000;
  rejects(input);
  input.now_ns = start;
  input.state = in.state;
  auto bad = input;
  bad.trajectory.goal_position.reset();
  rejects(bad);
  bad = input;
  bad.trajectory.header.session++;
  rejects(bad);
  bad = input;
  bad.state.tracked_frame = Frame::kImu;
  rejects(bad);
  bad = input;
  bad.motion = {ChassisMotionMode::kSpin, NAN};
  rejects(bad);
  bad = input;
  bad.trajectory.valid_until_ns = start;
  rejects(bad);
  bad = input;
  bad.trajectory.waypoints.front().time_from_start_s = .01;
  rejects(bad);
  bad = input;
  bad.trajectory.waypoints[1].time_from_start_s = 0.;
  rejects(bad);
  for (const Vec3d& v : {Vec3d(NAN, 0, 0), Vec3d(.5, .5, 0), Vec3d(0, 0, .1)}) {
    bad = input;
    bad.trajectory.waypoints.front().linear_velocity = v;
    rejects(bad);
  }
  // 预测位置均安全，但实际指令向侧方障碍移动。
  bad = input;
  bad.trajectory.waypoints.front().linear_velocity = {0, .5, 0};
  bad.terrain.surface.cells[13 * 50 + 10].traversal = Traversability::kBlocked;
  rejects(bad);
  // 直连弯道前视点会切过障碍，但逐段轨迹和当前向前指令都是安全的。
  auto corner = input;
  corner.trajectory.waypoints.resize(3);
  corner.trajectory.waypoints[0].linear_velocity = {.3, 0, 0};
  corner.trajectory.waypoints[1].pose.position = {1.31, 1.05, 0};
  corner.trajectory.waypoints[1].time_from_start_s = 1.;
  corner.trajectory.waypoints[1].linear_velocity = {0, .3, 0};
  corner.trajectory.waypoints[2].pose.position = {1.31, 1.45, 0};
  corner.trajectory.waypoints[2].time_from_start_s = 2.;
  corner.terrain.surface.cells[13 * 50 + 10].traversal =
      Traversability::kBlocked;
  controller.init();
  CHECK(controller.control(corner).status == DataStatus::kValid);
  controller.init();
  input.trajectory.goal_position = in.state.pose.position;
  const auto stopped = controller.control(input);
  CHECK(stopped.status == DataStatus::kValid && stopped.linear_velocity.isZero()
        && stopped.yaw_rate_rps > 0);
}

void checkChassisMotion(IControl& controller, const PlanningInput& in) {
  controller.init();
  Trajectory route;
  route.header = in.state.header;
  route.task_id = in.goal.task_id;
  route.terrain_session = in.terrain.surface.header.session;
  route.terrain_sequence = in.terrain.surface.header.sequence;
  route.valid_until_ns = in.state.valid_until_ns;
  route.status = PlanStatus::kReady;
  TrajectoryPoint start, finish;
  start.pose = in.state.pose;
  start.linear_velocity.x() = .4;
  finish.pose = start.pose;
  finish.pose.position.x() += 1.;
  finish.time_from_start_s = 2.5;
  route.waypoints = {start, finish};

  ControlInput input{1000000000, .02, in.state, route, in.terrain, in.robot};
  const auto normal = controller.control(input);
  CHECK(normal.status == DataStatus::kValid);
  CHECK(normal.linear_velocity.x() > 0);
  CHECK(normal.yaw_rate_rps > 0 && normal.yaw_rate_rps <= .08 + 1e-9);

  // Rotating the measured chassis leaves the positive map-X direction intact.
  const auto step = [&] {
    input.now_ns += 20000000;
    return controller.control(input);
  };
  input.motion = {ChassisMotionMode::kSpin, -2.};
  double last_rate = normal.yaw_rate_rps;
  for (int tick = 0; tick < 16; ++tick) {
    const double yaw = tick % 2 == 0 ? 3.13 : -3.13;
    input.state.pose.orientation = Eigen::AngleAxisd(yaw, Vec3d::UnitZ());
    const auto spin = step();
    CHECK(spin.status == DataStatus::kValid);
    const Vec3d world = input.state.pose.orientation * spin.linear_velocity;
    CHECK(world.x() > 0);
    CHECK(std::abs(world.y()) < 1e-9);
    CHECK(spin.yaw_rate_rps <= last_rate);
    CHECK(last_rate - spin.yaw_rate_rps <= .08 + 1e-9);
    last_rate = spin.yaw_rate_rps;
  }
  CHECK(std::abs(last_rate + in.robot.max_yaw_rate_rps) < 1e-9);

  input.state = in.state;
  input.motion = {ChassisMotionMode::kPathNormal};
  const auto resume_path = step();
  CHECK(resume_path.status == DataStatus::kValid);
  CHECK(resume_path.linear_velocity.x() > 0);
  CHECK(resume_path.yaw_rate_rps > last_rate);
  CHECK(resume_path.yaw_rate_rps - last_rate <= .08 + 1e-9);

  input.state.pose = finish.pose;
  input.motion = {ChassisMotionMode::kSpin, -2.};
  const auto at_goal = step();
  CHECK(at_goal.status == DataStatus::kValid);
  CHECK(at_goal.linear_velocity.isZero());
  CHECK(std::abs(at_goal.yaw_rate_rps - last_rate) < 1e-9);
  input.trajectory.status = PlanStatus::kArrived;
  const auto arrived = step();
  CHECK(arrived.linear_velocity.isZero() && arrived.yaw_rate_rps == last_rate);

  input.motion = {ChassisMotionMode::kPathNormal};
  const auto leave_spin = step();
  CHECK(leave_spin.status == DataStatus::kValid);
  CHECK(leave_spin.linear_velocity.isZero());
  CHECK(leave_spin.yaw_rate_rps > last_rate);
  CHECK(leave_spin.yaw_rate_rps - last_rate <= .08 + 1e-9);

  input.motion = {ChassisMotionMode::kSpin, 1.};
  input.state.state = LocalizationState::kLost;
  const auto stop = step();
  CHECK(stop.status != DataStatus::kValid);
  CHECK(stop.linear_velocity.isZero() && stop.yaw_rate_rps == 0);

  input.state = in.state;
  input.trajectory.status = PlanStatus::kReady;
  input.trajectory.waypoints.back().pose = in.state.pose;
  input.trajectory.waypoints.back().pose.orientation = Eigen::AngleAxisd(
      -.5, Vec3d::UnitZ());
  input.motion = {ChassisMotionMode::kPathNormal};
  const auto align_goal = step();
  CHECK(align_goal.status == DataStatus::kValid);
  CHECK(align_goal.linear_velocity.isZero() && align_goal.yaw_rate_rps < 0);
}

int main(int argc, char** argv) {
  try {
    const std::string algorithm = argc > 1 ? argv[1] : "jps_bspline";
    if (algorithm == "pct") {
      checkPct();
      return 0;
    }
    auto pf = pure::planner::makeFactoryFor(algorithm);
    CHECK(pure::planner::makeFactoryFor("jps")->createTypedProduct()
          != nullptr);
    throws([&] { pure::planner::makeFactoryFor("../../arbitrary"); });
    throws([&] { pure::controller::makeFactoryFor("unknown"); });
    auto cf = pure::controller::makeFactoryFor("omni_pid");
    auto mpc_factory = pure::controller::makeFactoryFor("mpc");
    auto mpc_product = mpc_factory->createTypedProduct();
    auto& mpc_controller = dynamic_cast<IControl&>(*mpc_product);
    CHECK(mpc_controller.getCtrlAlg() == ControlAlgorithm::kMpc);
    auto p = pf->createTypedProduct(), p2 = pf->createTypedProduct(),
         c = cf->createTypedProduct();
    CHECK(p.get() != p2.get());
    CHECK(p->module() == NavigationModule::kPlanner);
    CHECK(c->module() == NavigationModule::kController);
    auto& planner = dynamic_cast<IPlan&>(*p);
    auto& controller = dynamic_cast<IControl&>(*c);
    auto in = fixture();
    throws([&] { planner.globalPlan(in); });
    throws([&] { controller.control({}); });
    p->init();
    c->init();
    CHECK(p->getFreq() == 10);
    CHECK(c->getFreq() == 50);
    CHECK(controller.getCtrlAlg() == ControlAlgorithm::kPid);
    checkChassisMotion(controller, in);
    checkChassisMotion(mpc_controller, in);
    checkTimedVelocity(controller, in);
    checkTimedVelocity(mpc_controller, in);
    c->init();
    // A footprint overlapping a known wall may back out along its normal;
    // unknown cells and unsupported ground must remain hard stops.
    for (const std::string algorithm : {"omni_pid", "mpc"}) {
      auto product =
          pure::controller::makeFactoryFor(algorithm)->createTypedProduct();
      product->init();
      auto& control = dynamic_cast<IControl&>(*product);
      auto stuck = fixture();
      stuck.state.pose.position = {1.05, 1.05, 0};
      for (std::size_t y = 0; y < 50; ++y) {
        auto& cell = stuck.terrain.surface.cells[y * 50 + 11];
        cell.type = TerrainType::kObstacle;
        cell.traversal = Traversability::kBlocked;
      }
      auto escape = planner.globalPlan(stuck);
      CHECK(escape.recovering && escape.status == PlanStatus::kReady);
      CHECK(escape.waypoints.back().pose.position.x() < 1.0);
      auto local_escape = planner.localPlan(stuck, escape);
      CHECK(local_escape.recovering);
      auto command = control.control({1000000000, .02, stuck.state,
                                      local_escape, stuck.terrain,
                                      stuck.robot});
      CHECK(command.status == DataStatus::kValid
            && command.linear_velocity.x() < 0);
      CHECK(command.linear_velocity.norm() <= .12 + 1e-9
            && command.yaw_rate_rps == 0);
      auto timed = stuck;
      for (const auto now : {9100000000LL, 9200000000LL}) {
        timed.state.header.stamp_ns = now;
        timed.state.valid_until_ns = now + 300000000;
        timed.goal.header.stamp_ns = now;
        timed.goal.valid_until_ns = now + 300000000;
        auto& grid = timed.terrain.surface;
        grid.header.stamp_ns = now;
        grid.valid_until_ns = now + 300000000;
        for (auto& cell : grid.cells) {
          cell.observed_ns = now;
        }
        const auto global = planner.globalPlan(timed),
                   local = planner.localPlan(timed, global);
        CHECK(global.recovering);
        CHECK(control
                  .control({now, .02, timed.state, local, timed.terrain,
                            timed.robot})
                  .status
              != DataStatus::kValid);
      }
      // A forged retreat toward the wall is rejected by latest-map
      // validation.
      product->init();
      local_escape.waypoints.back().pose.position.x() = 1.5;
      CHECK(control
                .control({1000000000, .02, stuck.state, local_escape,
                          stuck.terrain, stuck.robot})
                .status
            != DataStatus::kValid);
      stuck.terrain.surface.cells[10 * 50 + 10].type = TerrainType::kHole;
      stuck.terrain.surface.cells[10 * 50 + 10].support =
          GroundSupport::kMissing;
      CHECK(!planner.globalPlan(stuck).recovering);
      stuck.terrain.surface.cells[10 * 50 + 10] = TerrainCell{};
      CHECK(!planner.globalPlan(stuck).recovering);
      stuck = fixture();
      stuck.state.pose.position = {1.05, 1.05, 0};
      for (std::size_t y = 0; y < 50; ++y) {
        auto& cell = stuck.terrain.surface.cells[y * 50 + 11];
        cell.type = TerrainType::kObstacle;
        cell.traversal = Traversability::kBlocked;
      }
      // Integrate commands with fresh leases to verify an actual transition
      // from overlap to normal planning instead of just checking a flag.
      product->init();
      bool cleared = false;
      for (int tick = 0; tick < 100; ++tick) {
        const auto now = 1000000000LL + tick * 20000000LL;
        stuck.state.header.stamp_ns = now;
        stuck.state.valid_until_ns = now + 300000000;
        stuck.goal.header.stamp_ns = now;
        stuck.goal.valid_until_ns = now + 300000000;
        auto& grid = stuck.terrain.surface;
        grid.header.stamp_ns = now;
        grid.valid_until_ns = now + 300000000;
        for (auto& cell : grid.cells) {
          cell.observed_ns = now;
        }
        auto global = planner.globalPlan(stuck);
        auto local = planner.localPlan(stuck, global);
        if (!global.recovering) {
          cleared = true;
          break;
        }
        const auto cmd = control.control(
            {now, .02, stuck.state, local, stuck.terrain, stuck.robot});
        CHECK(cmd.status == DataStatus::kValid);
        stuck.state.pose.position += cmd.linear_velocity * .02;
      }
      CHECK(cleared);
    }
    auto route = planner.globalPlan(in);
    CHECK(route.status == PlanStatus::kReady);
    CHECK(!route.waypoints.empty());
    CHECK(route.task_id == 42);
    CHECK(route.terrain_session == 1);
    auto local = planner.localPlan(in, route);
    CHECK(local.status == PlanStatus::kReady);
    CHECK(
        (local.waypoints.back().pose.position - in.goal.target.position).norm()
        < 1e-8);
    if (algorithm == "astar") {
      CHECK(route.waypoints.size() == 21);
      CHECK(local.waypoints.size() == route.waypoints.size());
    } else if (algorithm == "astar_bspline") {
      CHECK(route.waypoints.size() == 21);
      CHECK(local.waypoints.size() == 100);
    }
    // An off-center pose must advance under repeated local replanning. Spline
    // search anchors at cell centers used to create a stationary attractor.
    auto moving = fixture();
    moving.state.pose.position = {1.099, 1.099, 0};
    moving.goal.target.position = {4.05, 1.099, 0};
    for (std::size_t y = 4; y < 20; ++y) {
      for (std::size_t x = 20; x < 26; ++x) {
        moving.terrain.surface.cells[y * 50 + x].traversal =
            Traversability::kBlocked;
      }
    }
    const auto initial_moving = moving.state.pose.position;
    mpc_product->init();
    for (int step = 0; step < 100; ++step) {
      const auto stamp = 1000000000LL + step * 20000000LL;
      moving.state.header.stamp_ns = stamp;
      moving.state.valid_until_ns = stamp + 500000000;
      moving.goal.header.stamp_ns = stamp;
      moving.goal.valid_until_ns = stamp + 500000000;
      moving.terrain.surface.header.stamp_ns = stamp;
      moving.terrain.surface.valid_until_ns = stamp + 500000000;
      for (auto& cell : moving.terrain.surface.cells) {
        cell.observed_ns = stamp;
      }
      const auto global = planner.globalPlan(moving);
      const auto planned = planner.localPlan(moving, global);
      CHECK(planned.status == PlanStatus::kReady
            || planned.status == PlanStatus::kArrived);
      const auto command = mpc_controller.control(
          {stamp, .02, moving.state, planned, moving.terrain, moving.robot});
      if (command.status == DataStatus::kValid) {
        moving.state.pose.position += command.linear_velocity * .02;
      }
    }
    CHECK((moving.state.pose.position - initial_moving).head<2>().norm() > .5);
    mpc_product->init();
    // Cached global geometry survives the original pose/terrain lease, while
    // a refreshed local trajectory remains bounded by the latest
    // observations.
    auto short_lived = in;
    short_lived.state.valid_until_ns = 1050000000;
    short_lived.terrain.surface.valid_until_ns = 1050000000;
    auto cached_route = planner.globalPlan(short_lived);
    CHECK(cached_route.valid_until_ns > short_lived.state.valid_until_ns);
    auto refreshed = in;
    refreshed.state.header.stamp_ns = 1200000000;
    refreshed.state.valid_until_ns = 1250000000;
    refreshed.terrain.surface.header.stamp_ns = 1200000000;
    refreshed.terrain.surface.header.sequence++;
    refreshed.terrain.surface.valid_until_ns = 1250000000;
    auto refreshed_local = planner.localPlan(refreshed, cached_route);
    CHECK(refreshed_local.status == PlanStatus::kReady);
    CHECK(refreshed_local.valid_until_ns <= refreshed.state.valid_until_ns);
    CHECK(refreshed_local.valid_until_ns
          <= refreshed.terrain.surface.valid_until_ns);
    refreshed.state.header.stamp_ns = cached_route.valid_until_ns + 1;
    CHECK(planner.localPlan(refreshed, cached_route).status
          != PlanStatus::kReady);
    ControlInput control{1000000000, .02,        in.state,
                         local,      in.terrain, in.robot};
    mpc_product->init();
    auto mpc_command = mpc_controller.control(control);
    CHECK(mpc_command.status == DataStatus::kValid);
    CHECK(mpc_command.linear_velocity.norm() > 0);
    CHECK(mpc_command.linear_velocity.norm() <= in.robot.max_speed_mps + 1e-9);
    CHECK(mpc_controller.control(control).status != DataStatus::kValid);
    mpc_product->init();
    auto mpc_bad = control;
    mpc_bad.state.state = LocalizationState::kLost;
    CHECK(mpc_controller.control(mpc_bad).status != DataStatus::kValid);
    mpc_bad = control;
    mpc_bad.trajectory.terrain_session++;
    CHECK(mpc_controller.control(mpc_bad).status != DataStatus::kValid);
    auto cmd = controller.control(control);
    CHECK(cmd.status == DataStatus::kValid);
    CHECK(cmd.header.frame == Frame::kBase);
    CHECK(cmd.linear_velocity.norm() > 0);
    CHECK(cmd.linear_velocity.norm() <= in.robot.max_speed_mps);
    CHECK(cmd.valid_until_ns <= local.valid_until_ns);
    CHECK(controller.control(control).status != DataStatus::kValid);
    c->init();
    CHECK(controller.control(control).status == DataStatus::kValid);
    control.now_ns += 20000000;
    control.trajectory.terrain_sequence++;
    CHECK(controller.control(control).status != DataStatus::kValid);
    control.trajectory = local;
    control.dt_s = std::numeric_limits<double>::quiet_NaN();
    CHECK(controller.control(control).linear_velocity.isZero());
    control.dt_s = .02;
    control.now_ns = local.valid_until_ns;
    CHECK(controller.control(control).status != DataStatus::kValid);
    auto bad = in;
    bad.goal.task_id++;
    CHECK(planner.localPlan(bad, route).status != PlanStatus::kReady);
    bad = in;
    bad.terrain.surface.header.sequence++;
    CHECK(planner.localPlan(bad, route).terrain_sequence == 2);
    bad = in;
    bad.terrain.surface.header.session++;
    CHECK(planner.localPlan(bad, route).status != PlanStatus::kReady);
    bad = in;
    bad.state.state = LocalizationState::kLost;
    CHECK(planner.globalPlan(bad).status != PlanStatus::kReady);
    bad = in;
    bad.robot.configured = false;
    CHECK(planner.globalPlan(bad).status != PlanStatus::kReady);
    for (auto type :
         {TerrainType::kUnknown, TerrainType::kHole, TerrainType::kPassage}) {
      bad = in;
      for (auto& cell : bad.terrain.surface.cells) {
        cell.type = type;
      }
      CHECK(planner.globalPlan(bad).status != PlanStatus::kReady);
    }
    bad = in;
    for (auto& cell : bad.terrain.surface.cells) {
      cell.support = GroundSupport::kMissing;
    }
    CHECK(planner.globalPlan(bad).status != PlanStatus::kReady);
    bad = in;
    for (auto& cell : bad.terrain.surface.cells) {
      cell.slope_rad = .5;
    }
    CHECK(planner.globalPlan(bad).status != PlanStatus::kReady);
    bad = in;
    for (auto& cell : bad.terrain.surface.cells) {
      cell.clearance_m = .1;
    }
    CHECK(planner.globalPlan(bad).status != PlanStatus::kReady);
    bad = in;
    auto detour = fixture();
    detour.goal.target.position = {4.05, 1.05, 0};
    for (std::size_t y = 4; y < 20; ++y) {
      for (std::size_t x = 20; x < 26; ++x) {
        detour.terrain.surface.cells[y * 50 + x].traversal =
            Traversability::kBlocked;
      }
    }
    CHECK(planner.globalPlan(detour).status == PlanStatus::kReady);
    for (std::size_t y = 0; y < 50; ++y) {
      bad.terrain.surface.cells[y * 50 + 20].traversal =
          Traversability::kBlocked;
    }
    CHECK(planner.globalPlan(bad).status != PlanStatus::kReady);
    c->init();
    control = {1000000000, .02, in.state, local, bad.terrain, in.robot};
    cmd = controller.control(control);
    CHECK(cmd.status != DataStatus::kValid);
    CHECK(cmd.linear_velocity.isZero());
    CHECK(cmd.yaw_rate_rps == 0);
    bad = in;
    bad.goal.task = NavigationTask::kHold;
    route = planner.globalPlan(bad);
    CHECK(route.status == PlanStatus::kArrived);
    c->init();
    control = {1000000000, .02, in.state, route, in.terrain, in.robot};
    CHECK(controller.control(control).linear_velocity.isZero());
    throws([&] { dynamic_cast<IPlan&>(*p2).globalPlan(in); });
    // Configuration is read once by the factory, not at product creation.
    const auto tmp = std::filesystem::temp_directory_path()
                   / ("pure_nav_motion_config_test_" + algorithm + ".yaml");
    std::ifstream source(pure::planner::defaultConfigPath());
    std::ostringstream contents;
    contents << source.rdbuf();
    {
      std::ofstream f(tmp);
      f << contents.str();
    }
    auto snapshot = pure::planner::makeFactory(tmp);
    {
      std::ofstream f(tmp);
      f << "version: 1\nalgorithm: unsupported\n";
    }
    throws([&] { pure::planner::makeFactory(tmp); });
    auto independent = snapshot->createTypedProduct();
    independent->init();
    CHECK(dynamic_cast<IPlan&>(*independent).globalPlan(in).status
          == PlanStatus::kReady);
    throws([&] { pure::controller::makeFactory(tmp); });
    {
      std::ofstream f(tmp);
      f << contents.str() << "frequency_hz: 20\n";
    }
    throws([&] { pure::planner::makeFactory(tmp); });
    std::ifstream controller_source(pure::controller::defaultConfigPath());
    std::ostringstream controller_contents;
    controller_contents << controller_source.rdbuf();
    {
      std::ofstream f(tmp);
      f << controller_contents.str();
    }
    auto controller_snapshot = pure::controller::makeFactory(tmp);
    std::filesystem::remove(tmp);
    auto c2 = controller_snapshot->createTypedProduct();
    c2->init();
    CHECK(c2.get() != c.get());
    control = {1000000000, .04, in.state, local, in.terrain, in.robot};
    CHECK(dynamic_cast<IControl&>(*c2).control(control).status
          == DataStatus::kValid);
    bad = in;
    bad.state.header.frame = Frame::kOdom;
    CHECK(planner.globalPlan(bad).status != PlanStatus::kReady);
    bad = in;
    bad.state.header.stamp_ns = 2000000001;
    CHECK(planner.globalPlan(bad).status != PlanStatus::kReady);
    bad = in;
    bad.goal.target.position.x() = std::numeric_limits<double>::quiet_NaN();
    CHECK(planner.globalPlan(bad).status != PlanStatus::kReady);
    std::cout << algorithm << " motion factory contracts passed\n";
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
