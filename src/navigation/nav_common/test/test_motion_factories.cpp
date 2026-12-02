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
int main() {
  try {
    auto pf = pure::planner::makeFactoryFor("jps_bspline");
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
    // Cached global geometry survives the original pose/terrain lease, while a
    // refreshed local trajectory remains bounded by the latest observations.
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
                   / "pure_nav_motion_config_test.yaml";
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
    std::cout << "motion factory contracts passed\n";
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
