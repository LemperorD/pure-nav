#include <iostream>
#include <stdexcept>

#include "perception/terrain/dynamic_tracker.hpp"

int main() {
  using namespace pure::core;
  try {
    pure::perception::DynamicTracker tracker;
    TerrainInput input;
    input.robot.length_m = .2;
    input.robot.width_m = .2;
    const auto frame = [&](int tick, double x) {
      input.state.header = {1000000000LL + tick * 200000000LL,
                            std::uint64_t(tick + 1), 1, Frame::kMap};
      input.registered_scan.header = input.state.header;
      input.registered_scan.complete = true;
      input.registered_scan.points.clear();
      for (int i = 0; i < 5; ++i) {
        LidarPoint point;
        point.position = {float(x + i * .01), 1.f, .4f};
        input.registered_scan.points.push_back(point);
      }
      return tracker.update(input);
    };
    if (!frame(0, 2.).empty()) {
      throw std::runtime_error("first frame velocity invented");
    }
    auto moving = frame(1, 2.1);
    if (moving.size() != 1 || std::abs(moving[0].velocity.x() - .5) > 1e-5) {
      throw std::runtime_error("metric constant velocity tracking");
    }
    input.state.header.stamp_ns += 200000000;
    input.registered_scan.points.clear();
    if (tracker.update(input).empty()) {
      throw std::runtime_error("occlusion erased obstacle");
    }
    input.state.header.session = 2;
    if (!tracker.update(input).empty()) {
      throw std::runtime_error("old session reused");
    }
    std::cout << "dynamic tracker velocity, occlusion, session reset passed\n";
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
