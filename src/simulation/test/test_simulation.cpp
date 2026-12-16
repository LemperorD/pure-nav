#include <cmath>
#include <limits>
#include <type_traits>

#include "simulation/backends/gazebo_classic/gazebo_classic.hpp"
#include "test_check.hpp"

namespace {
  template <class Exception, class Function>
  bool throws(Function function) {
    try {
      function();
    } catch (const Exception&) {
      return true;
    }
    return false;
  }

  void contracts() {
    using namespace pure::simulation;
    static_assert(
        std::is_base_of_v<pure::core::IFactory, GazeboClassicFactory>);
    const auto config = loadConfig(PURE_NAV_CLASSIC_CONFIG);
    CHECK(config.world.is_absolute());
    if (!gazeboClassicAvailable()) {
      CHECK(throws<std::runtime_error>([&] { makeFactory(config); }));
      auto bad = config;
      bad.step_size_s = 0;
      CHECK(throws<std::invalid_argument>([&] { makeFactory(bad); }));
      return;
    }
    auto factory = makeFactory(PURE_NAV_CLASSIC_CONFIG);
    auto first = factory->createTypedProduct();
    auto second = factory->createProduct();
    CHECK(first.get() != second.get());
    CHECK(first->backend() == pure::core::SimulationBackend::kGazeboClassic);
    CHECK_NEAR(first->getFreq(), 1000.0, 1e-9);
    CHECK(!first->running());
    CHECK(throws<std::logic_error>([&] { first->start(); }));
    CHECK(throws<std::logic_error>([&] { first->step(); }));
    CHECK(throws<std::logic_error>([&] { first->state(); }));
    CHECK(throws<std::invalid_argument>([&] {
      first->setVelocity({std::numeric_limits<double>::quiet_NaN(), 0, 0},
                         pure::core::Vec3d::Zero());
    }));
    for (double dt :
         {0.0, -0.1, 1.0, std::numeric_limits<double>::infinity()}) {
      auto bad = config;
      bad.step_size_s = dt;
      CHECK(throws<std::invalid_argument>([&] { GazeboClassic product(bad); }));
    }
    if (!gazeboClassicAvailable()) {
      CHECK(throws<std::runtime_error>([&] { first->init(); }));
      CHECK(!first->running());
      first->stop();
      first->stop();
      return;
    }
    first->init();
    CHECK_NEAR(first->state().time_s, 0.0, 1e-9);
    CHECK(throws<std::logic_error>([&] { second->init(); }));
    first->start();
    first->start();
    first->setVelocity({1, 0, 0}, pure::core::Vec3d::Zero());
    for (int i = 0; i < 10; ++i) {
      first->step();
    }
    CHECK_NEAR(first->state().time_s, 0.01, 1e-8);
    CHECK(first->state().pose.position.x() > 0.005);
    auto& classic = dynamic_cast<GazeboClassic&>(*first);
    pure::core::DataHeader header{1000000000, 1, 1, pure::core::Frame::kMap};
    const auto scan = classic.lidar(header);
    CHECK(scan.complete && scan.points.size() > 100);
    CHECK(scan.points.size() <= 360 * 16);
    CHECK(scan.header.session == 1 && scan.end_ns == header.stamp_ns);
    for (const auto& point : scan.points) {
      CHECK(point.position.allFinite());
    }
    const auto terrain = classic.terrainTruth(header);
    CHECK(terrain.status == pure::core::DataStatus::kValid);
    CHECK(terrain.surface.valid());
    CHECK(terrain.surface.at(40, 40).support
          == pure::core::GroundSupport::kSupported);
    CHECK(terrain.surface.at(40, 40).traversal
          == pure::core::Traversability::kTraversable);
    header.frame = pure::core::Frame::kBase;
    CHECK(throws<std::invalid_argument>([&] { classic.lidar(header); }));
    CHECK(throws<std::invalid_argument>([&] { classic.terrainTruth(header); }));
    first->stop();
    first->stop();
    CHECK(!first->running());
    CHECK(throws<std::logic_error>([&] { first->step(); }));
    first->init();
    CHECK_NEAR(first->state().time_s, 0.0, 1e-9);
    CHECK_NEAR(first->state().pose.position.x(), 0.0, 1e-9);
    first->start();
    first->step();
    CHECK_NEAR(first->state().pose.position.x(), 0.0, 1e-6);
  }
}  // namespace

int main() {
  pure_nav_test::run("simulation contracts", contracts);
  return pure_nav_test::summary();
}
