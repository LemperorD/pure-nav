#include <unistd.h>

#include <fstream>
#include <iostream>
#include <stdexcept>

#include "nav_common/runtime/navigation_backend.hpp"

namespace {

  void check(bool value) {
    if (!value) {
      throw std::runtime_error("backend lifetime check failed");
    }
  }

}  // namespace

int main(int argc, char** argv) {
  const auto marker = std::filesystem::temp_directory_path()
                    / ("pure-nav-backend-" + std::to_string(getpid()));
  try {
    check(argc == 2);
    for (const auto* config : {"null", "no_input"}) {
      bool rejected = false;
      try {
        pure::app::loadNavigationBackend(argv[1], config);
      } catch (const std::exception&) {
        rejected = true;
      }
      check(rejected);
    }

    {
      pure::app::ReadChassisMotion read_chassis_motion = nullptr;
      auto backend = pure::app::loadNavigationBackend(argv[1], marker,
                                                      &read_chassis_motion);
      pure::core::LocalizationInput input;
      check(backend->next(input)
            == pure::app::NavigationInputStatus::kFinished);
      auto moved_backend = std::move(backend);
      check(!backend && moved_backend);
      pure::core::ChassisMotion motion;
      check(read_chassis_motion
            && read_chassis_motion(moved_backend.get(), &motion));
      check(motion.mode == pure::core::ChassisMotionMode::kSpin
            && motion.spin_rate_rps == -.5);
    }
    std::ifstream file(marker);
    std::string line;
    std::getline(file, line);
    check(line == "released");
    std::filesystem::remove(marker);
    std::cout << "backend lifetime tests passed\n";
  } catch (const std::exception& error) {
    std::filesystem::remove(marker);
    std::cerr << error.what() << '\n';
    return 1;
  }
}
