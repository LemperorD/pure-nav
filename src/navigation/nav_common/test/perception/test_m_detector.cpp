#include <iostream>
#include <stdexcept>

#include "perception/M-detector/m_detector.hpp"

namespace {
  pure::core::TerrainInput frame(std::uint64_t sequence, float depth,
                                 std::uint64_t session = 1) {
    using namespace pure::core;
    TerrainInput input;
    const auto stamp = static_cast<Timestamp>(sequence) * 100000000;
    input.state.header = {stamp, sequence, session, Frame::kOdom};
    input.state.state = LocalizationState::kTracking;
    input.state.scan_sequence = sequence;
    input.state.scan_session = session;
    auto& scan = input.registered_scan;
    scan.header = input.state.header;
    scan.end_ns = stamp;
    scan.complete = true;
    for (int y = -6; y <= 6; ++y) {
      for (int z = -4; z <= 4; ++z) {
        LidarPoint p;
        p.position = {depth, depth * y * .02F, depth * z * .02F};
        p.intensity = 12;
        scan.points.push_back(p);
      }
    }
    return input;
  }

  void check(bool value, const char* message) {
    if (!value) {
      throw std::runtime_error(message);
    }
  }
}  // namespace

int main() {
  try {
    pure::perception::MDetector detector;
    for (std::uint64_t i = 1; i < 17; ++i) {
      check(detector.movingPoints(frame(i, 5.F)).points.empty(),
            "stationary wall produced motion events");
    }
    const auto foreground = detector.movingPoints(frame(17, 2.F));
    check(foreground.complete && foreground.header.sequence == 17
              && !foreground.points.empty(),
          "foreground occlusion was not detected");
    for (const auto& p : foreground.points) {
      check(p.position.x() == 2.F && p.intensity == 12,
            "segmentation changed point coordinates or intensity");
    }
    bool duplicate = false;
    try {
      detector.movingPoints(frame(17, 2.F));
    } catch (const std::invalid_argument&) {
      duplicate = true;
    }
    check(duplicate, "duplicate scan was accepted");
    check(detector.movingPoints(frame(17, 2.F, 2)).points.empty(),
          "depth history leaked into a new session");
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
