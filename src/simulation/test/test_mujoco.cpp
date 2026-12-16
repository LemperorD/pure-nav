#include <limits>
#include <type_traits>

#include "simulation/backends/mujoco/mujoco.hpp"
#include "test_check.hpp"

namespace {
  template <class E, class F>
  bool throws(F f) {
    try {
      f();
    } catch (const E&) {
      return true;
    }
    return false;
  }
  void contracts() {
    using namespace pure::simulation;
    using pure::core::Vec3d;
    static_assert(std::is_base_of_v<pure::core::ISimulation, MujocoSim>);
    auto config = loadConfig(PURE_NAV_MUJOCO_CONFIG);
    CHECK(config.backend == "mujoco");
    auto factory = makeFactory(config);
    auto product = factory->createTypedProduct();
    auto second = factory->createTypedProduct();
    CHECK(product.get() != second.get());
    CHECK(dynamic_cast<MujocoSim*>(product.get()));
    CHECK(product->backend() == pure::core::SimulationBackend::kMujoco);
    CHECK_NEAR(product->getFreq(), 1000., 1e-9);
    CHECK(!product->running());
    CHECK(throws<std::logic_error>([&] { product->state(); }));
    CHECK(throws<std::logic_error>([&] { product->start(); }));
    CHECK(throws<std::logic_error>([&] { product->step(); }));
    config.render_sensors = true;
    CHECK(throws<std::invalid_argument>([&] { makeFactory(config); }));
    config = loadConfig(PURE_NAV_MUJOCO_CONFIG);
    if (!mujocoAvailable()) {
      CHECK(throws<std::runtime_error>([&] { product->init(); }));
      return;
    }
    product->init();
    const auto initial = product->state();
    product->start();
    product->start();
    CHECK(throws<std::invalid_argument>([&] {
      product->setVelocity({std::numeric_limits<double>::quiet_NaN(), 0, 0},
                           Vec3d::Zero());
    }));
    product->setVelocity({1, 0, 0}, Vec3d::Zero());
    for (int i = 0; i < 100; ++i)
      product->step();
    CHECK_NEAR(product->state().time_s - initial.time_s, .1, 1e-8);
    CHECK(product->state().pose.position.x() > initial.pose.position.x() + .08);
    CHECK_NEAR(product->state().linear_velocity.x(), 1., .05);
    product->setVelocity(Vec3d::Zero(), {0, 0, 1});
    for (int i = 0; i < 1000; ++i)
      product->step();
    const auto turned = product->state();
    CHECK_NEAR(turned.angular_velocity.z(), 1., .05);

    // 射线真值：雷达应命中场地网格，且不含底盘自回波。
    pure::core::DataHeader header{0, 1, 1, pure::core::Frame::kMap};
    auto* mujoco = dynamic_cast<MujocoSim*>(product.get());
    pure::core::PointCloudMap nonstatic_returns;
    const auto scan = mujoco->lidar(header, &nonstatic_returns);
    CHECK(nonstatic_returns.complete);
    CHECK(nonstatic_returns.points.empty());
    CHECK(scan.complete);
    CHECK(scan.header.frame == pure::core::Frame::kMap);
    CHECK(!scan.points.empty());
    for (const auto& p : scan.points) {
      CHECK(std::isfinite(p.position.x()) && std::isfinite(p.position.y())
            && std::isfinite(p.position.z()));
    }
    const auto terrain = mujoco->terrainTruth(header);
    CHECK(terrain.status == pure::core::DataStatus::kValid);
    CHECK(terrain.surface.valid());
    CHECK(terrain.surface.width > 0 && terrain.surface.height > 0);
    CHECK(terrain.volume != nullptr);
    bool observed = false;
    for (const auto& cell : terrain.surface.cells) {
      if (std::isfinite(cell.ground_z)) {
        observed = true;
        break;
      }
    }
    CHECK(observed);

    product->setVelocity({1, 0, 0}, Vec3d::Zero());
    for (int i = 0; i < 100; ++i)
      product->step();
    // 转向 1 rad 后，车体系 +x 主要投影到世界系 +y。
    CHECK(product->state().pose.position.y() > turned.pose.position.y() + .06);
    product->stop();
    product->stop();
    CHECK(!product->running());
    CHECK(throws<std::logic_error>([&] { product->step(); }));
    product->start();
    product->step();
    CHECK(product->state().linear_velocity.norm() < .05);
    product->init();
    CHECK(!product->running());
    CHECK_NEAR(product->state().time_s, initial.time_s, 1e-9);
    CHECK_NEAR(product->state().pose.position.x(), initial.pose.position.x(),
               1e-9);
    second->init();
    second->start();
    const auto first_time = product->state().time_s;
    second->step();
    CHECK_NEAR(product->state().time_s, first_time, 1e-9);
    config = loadConfig(PURE_NAV_MUJOCO_CONFIG);
    config.model = "missing";
    MujocoSim missing(config);
    CHECK(throws<std::runtime_error>([&] { missing.init(); }));
    config.model = "chassis";
    config.step_size_s = .002;
    MujocoSim mismatch(config);
    CHECK(throws<std::invalid_argument>([&] { mismatch.init(); }));
  }
}  // namespace
int main() {
  pure_nav_test::run("MuJoCo contracts", contracts);
  return pure_nav_test::summary();
}
