#include <algorithm>

#include "../../test/slam/test_helpers.hpp"
#include "nav_common/runtime/navigation_runtime.hpp"

int main() {
  try {
    for (const auto* name : {"superlio", "pointlio", "fasterlio", "fastlio2"}) {
      auto algorithm = factory(name);
      app::NavigationConfig config;
      config.output_map = configurationFiles().directory / "map.xyz";
      app::NavigationRuntime runtime(config, *algorithm);
      runtime.process(scan(0, 1));
      check(!runtime.occupancySnapshot(),
            "bootstrap must not publish occupancy");
      for (int i = 2; i <= 5; ++i) {
        runtime.process(scan((i - 1) * 10000000, i));
      }
      const auto grid = runtime.occupancySnapshot();
      check(grid && grid->header.sequence == 5
                && grid->header.frame == core::Frame::kMap,
            "runtime must generate matching occupancy snapshot");
      check(std::count(grid->cells.begin(), grid->cells.end(),
                       core::Occupancy::kOccupied)
                > 0,
            "registered SLAM observations must generate occupied cells");
      auto far = scan(50000000, 6);
      for (auto& point : far.scan.points) {
        point.position *= 100;
      }
      runtime.process(far);
      check(!runtime.occupancySnapshot(),
            "degraded localization must clear occupancy");
      std::cout << name << " registered scan -> ROG-Map runtime passed\n";
    }
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
