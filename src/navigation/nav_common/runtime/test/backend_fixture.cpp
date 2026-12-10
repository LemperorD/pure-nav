#include <fstream>
#include <string>

#include "nav_common/runtime/navigation_backend.hpp"

extern "C" pure::app::NavigationBackend* pure_nav_create_backend(
    const char* config_path) {
  const std::string path(config_path);
  if (path == "null") {
    return nullptr;
  }

  auto backend = std::make_unique<pure::app::NavigationBackend>();
  if (path != "no_input") {
    backend->next = [](auto&) {
      return pure::app::NavigationInputStatus::kFinished;
    };
  }
  backend->publish = [path](const auto&) {
    if (path == "no_input") {
      return;
    }
    std::ofstream(path, std::ios::app) << "released\n";
  };
  return backend.release();
}

extern "C" void pure_nav_destroy_backend(
    pure::app::NavigationBackend* backend) {
  backend->publish({});
  delete backend;
}

extern "C" bool pure_nav_read_chassis_motion(
    pure::app::NavigationBackend*, pure::core::ChassisMotion* motion) {
  *motion = {pure::core::ChassisMotionMode::kSpin, -.5};
  return true;
}
