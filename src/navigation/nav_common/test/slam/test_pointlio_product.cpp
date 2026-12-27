#include "slam/parameters.hpp"
#include "test_helpers.hpp"

namespace {
  void checkModelSelection() {
    auto profile = YAML::LoadFile(slam::defaultConfigPath("pointlio").string());
    auto create = [&] {
      return slam::makeFactory(configurationFiles().save(profile));
    };
    auto solver = profile["solver"];
    solver.remove("imu_model");
    solver.remove("gyro_saturation_rps");
    solver.remove("acceleration_saturation_mps2");
    check(create() != nullptr, "default input model");
    solver["imu_model"] = "unknown";
    rejects(create);
    solver["imu_model"] = "output";
    check(create() != nullptr, "default output limits");
    solver["gyro_saturation_rps"] = 0.;
    rejects(create);
    solver["gyro_saturation_rps"] = 10.;
    solver["acceleration_saturation_mps2"] = -1.;
    rejects(create);
  }
}  // namespace

int main() {
  try {
    checkModelSelection();
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
