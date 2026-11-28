#include "gazebo_sim.hpp"
#include "test_check.hpp"

void contracts() {
  using namespace pure::simulation;
  auto factory = makeFactory(PURE_NAV_GZ_CONFIG);
  auto sim = factory->createTypedProduct();
  CHECK(sim->backend() == pure::core::SimulationBackend::kGazeboSim);
  CHECK(!sim->running());
  sim->init();
  CHECK_NEAR(sim->state().time_s, .001, 1e-9);
  sim->start();
  sim->setVelocity({1, 0, 0}, pure::core::Vec3d::Zero());
  for (int i = 0; i < 100; ++i) {
    sim->step();
  }
  CHECK_NEAR(sim->state().time_s, .101, 1e-8);
  CHECK(sim->state().pose.position.x() > .05);
  auto& gz = dynamic_cast<GazeboSim&>(*sim);
  pure::core::DataHeader h{1000000000, 1, 1, pure::core::Frame::kMap};
  CHECK(gz.lidar(h).points.size() > 100);
  const auto terrain = gz.terrainTruth(h);
  CHECK(terrain.surface.at(40, 40).traversal
        == pure::core::Traversability::kTraversable);
  CHECK(terrain.surface.at(50, 40).traversal
        == pure::core::Traversability::kBlocked);
  sim->stop();
  CHECK(!sim->running());
  sim->init();
  CHECK_NEAR(sim->state().time_s, .001, 1e-9);
  CHECK_NEAR(sim->state().pose.position.x(), 0.0, 1e-9);
}
int main() {
  pure_nav_test::run("Gazebo Sim contracts", contracts);
  return pure_nav_test::summary();
}
