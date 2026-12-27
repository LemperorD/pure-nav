#include "test_helpers.hpp"

int main() {
  try {
    for (const auto* name : {"superlio", "pointlio", "fasterlio", "fastlio2"}) {
      auto algorithm_factory = factory(name);
      auto product = algorithm_factory->createTypedProduct();
      auto* p = dynamic_cast<core::ISlam*>(product.get());
      check(p && p->module() == core::NavigationModule::kSlam,
            "factory family");
      auto first = scan(0, 1);
      rejects([&] { p->localize(first); });
      p->init();
      auto initial = p->localize(first);
      check(initial.state == core::LocalizationState::kInitializing,
            "bootstrap status");
      auto map = p->map(first);
      auto size = map.points.size();
      check(size > 0, "mapping output");
      check(p->map(first).points.size() == size,
            "duplicate scan integrated twice");
      auto changed = first;
      changed.scan.points[0].position.x() += .1F;
      rejects([&] { p->map(changed); });
      auto second = scan(10000000, 2);
      auto state = p->localize(second);
      check(state.state == core::LocalizationState::kTracking,
            "stationary scan must track");
      check(state.pose.position.norm() < .02, "stationary drift");
      check(state.header.frame == core::Frame::kMap && state.scan_sequence == 2,
            "output identity");
      rejects([&] { p->localize(first); });
      auto invalid = scan(20000000, 3);
      invalid.scan.points[0].offset_ns = 20000000;
      rejects([&] { p->localize(invalid); });
      p->setPriorMap(map);
      p->setMode(core::ISlam::SlamMode::kLocalization);
      check(p->getMode() == core::ISlam::SlamMode::kLocalization, "mode");
      rejects([&] { p->map(first); });
      check(p->localize(first).state == core::LocalizationState::kTracking,
            "prior localization");
      auto independent = algorithm_factory->createTypedProduct();
      independent->init();
      check(dynamic_cast<core::ISlam*>(independent.get())->localize(first).state
                == core::LocalizationState::kInitializing,
            "independent instance");
      p->init();
      check(p->localize(first).state == core::LocalizationState::kTracking,
            "init retains prior");
      // A translated scan against a fixed prior must produce an actual pose
      // correction.
      const core::Vec3d shifted(.04, -.03, .02);
      auto correcting = factory(name, shifted)->createTypedProduct();
      auto* correction = dynamic_cast<core::ISlam*>(correcting.get());
      correction->setPriorMap(map);
      correction->setMode(core::ISlam::SlamMode::kLocalization);
      correction->init();
      auto corrected = correction->localize(first);
      check(corrected.state == core::LocalizationState::kTracking,
            "correction tracking");
      check(corrected.pose.position.norm() < shifted.norm(),
            "filter must correct pose against prior");
      // Per-point scheduling, including unsorted acquisition times, and missing
      // matches.
      auto timed = scan(10000000, 2);
      for (std::size_t k = 0; k < timed.scan.points.size(); ++k) {
        timed.scan.points[k].offset_ns = static_cast<std::uint32_t>((k % 9)
                                                                    * 1000000);
      }
      check(correction->localize(timed).state
                == core::LocalizationState::kTracking,
            "per-point time tracking");
      auto far = scan(20000000, 3);
      for (auto& point : far.scan.points) {
        point.position *= 100;
      }
      auto degraded = correction->localize(far);
      check(degraded.state == core::LocalizationState::kDegraded,
            "no matches must degrade");
      check(degraded.valid_until_ns == far.scan.end_ns,
            "degraded pose must not be marked valid");
      auto invalid_imu = scan(30000000, 4);
      invalid_imu.imu.back().header.stamp_ns -= 1;
      rejects([&] { correction->localize(invalid_imu); });
      auto fresh = factory(name)->createTypedProduct();
      fresh->init();
      auto* fresh_slam = dynamic_cast<core::ISlam*>(fresh.get());
      rejects(
          [&] { fresh_slam->setMode(core::ISlam::SlamMode::kLocalization); });
      auto bad_frame = first;
      bad_frame.scan.header.frame = core::Frame::kBase;
      rejects([&] { fresh_slam->localize(bad_frame); });
      auto unordered = first;
      unordered.imu[1].header.stamp_ns = 0;
      rejects([&] { fresh_slam->localize(unordered); });
      auto moving_product = factory(name)->createTypedProduct();
      moving_product->init();
      auto* moving = dynamic_cast<core::ISlam*>(moving_product.get());
      moving->localize(first);
      const auto before = moving->map(first).points.size();
      auto rotating = scan(10000000, 2);
      for (auto& m : rotating.imu) {
        m.angular_velocity.z() = 1;
      }
      for (auto& point : rotating.scan.points) {
        point.position *= 100;
      }
      auto rotation = moving->localize(rotating);
      const double angle = Eigen::AngleAxisd(rotation.pose.orientation).angle();
      check(angle > .005 && angle < .015, "IMU angular propagation");
      check(moving->map(rotating).points.size() == before,
            "failed registration must not contaminate map");
      std::cout << name << " passed\n";
    }
    // Saturated axes are ignored independently in the 30-dimensional model.
    auto& output_config = configurationFiles();
    auto point_profile = YAML::LoadFile(
        slam::defaultConfigPath("pointlio").string());
    point_profile["solver"]["imu_model"] = "output";
    auto output_product = slam::makeFactory(output_config.save(point_profile))
                              ->createTypedProduct();
    auto& point_output = dynamic_cast<core::ISlam&>(*output_product);
    point_output.init();
    point_output.localize(scan(0, 1));
    auto saturated = scan(10000000, 2);
    for (auto& measurement : saturated.imu) {
      measurement.angular_velocity = {100., 0., .2};
    }
    const auto state = point_output.localize(saturated);
    check(state.state == core::LocalizationState::kTracking,
          "output-state tracking");
    check(std::abs(state.angular_velocity.x()) < .05
              && state.angular_velocity.z() > .05,
          "output-state IMU saturation mask");
    rejects([] { factory("invalid"); });
    auto& files = configurationFiles();
    auto bad = YAML::Clone(files.base);
    bad["map"]["voxel_size_m"] = 0;
    rejects([&] { slam::makeFactory(files.save(bad)); });
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
