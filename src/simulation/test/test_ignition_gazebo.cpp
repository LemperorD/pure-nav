#include <limits>
#include <type_traits>

#include "simulation/backends/ignition/ignition_gazebo.hpp"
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
    static_assert(std::is_base_of_v<pure::core::ISimulation, IgnitionGazebo>);
    auto config = loadConfig(PURE_NAV_IGNITION_CONFIG);
    CHECK(config.backend == "ignition");
    auto factory = makeFactory(config);
    auto product = factory->createTypedProduct();
    auto second = factory->createTypedProduct();
    CHECK(product.get() != second.get());
    CHECK(dynamic_cast<IgnitionGazebo*>(product.get()));
    CHECK(product->backend() == pure::core::SimulationBackend::kIgnitionGazebo);
    CHECK_NEAR(product->getFreq(), 1000., 1e-9);
    CHECK(!product->running());
    CHECK(throws<std::logic_error>([&] { product->state(); }));
    CHECK(throws<std::logic_error>([&] { product->start(); }));
    CHECK(throws<std::logic_error>([&] { product->step(); }));
    config.chassis_link.clear();
    CHECK(throws<std::invalid_argument>([&] { makeFactory(config); }));
    config = loadConfig(PURE_NAV_IGNITION_CONFIG);
    config.render_sensors = true;
    CHECK(throws<std::invalid_argument>([&] { IgnitionGazebo bad(config); }));
    if (!ignitionGazeboAvailable()) {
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
    product->setVelocity({1, 0, 0}, Vec3d::Zero());
    for (int i = 0; i < 100; ++i)
      product->step();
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
    // Factory products own independent worlds and command state.
    second->init();
    second->start();
    const auto first_time = product->state().time_s;
    second->step();
    CHECK_NEAR(product->state().time_s, first_time, 1e-9);
    config = loadConfig(PURE_NAV_IGNITION_CONFIG);
    config.model = "missing";
    IgnitionGazebo missing(config);
    CHECK(throws<std::runtime_error>([&] { missing.init(); }));
    config.model = "robot";
    config.step_size_s = .002;
    IgnitionGazebo mismatch(config);
    CHECK(throws<std::invalid_argument>([&] { mismatch.init(); }));
  }
}  // namespace
int main() {
  pure_nav_test::run("Ignition Gazebo contracts", contracts);
  return pure_nav_test::summary();
}
