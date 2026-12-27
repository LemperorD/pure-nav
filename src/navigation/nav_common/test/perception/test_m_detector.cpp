#include <algorithm>
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <vector>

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

  // 20 Hz、同一面静止墙反复跨越深度图轮换边界，防止旧像素残留。
  void sparseHistory() {
    pure::perception::MDetector detector;
    std::vector<double> times;
    for (int i = 1; i <= 100; ++i) {
      auto input = frame(i, 4.F);
      input.state.header.stamp_ns /= 2;
      auto& scan = input.registered_scan;
      scan.header = input.state.header;
      scan.end_ns = scan.header.stamp_ns;
      for (int j = 0; j < 1024; ++j) {
        pure::core::LidarPoint point;
        point.position = {6.F, (j % 128 - 64) * .09F, (j / 128) * .16F};
        scan.points.push_back(point);
      }
      const auto start = std::chrono::steady_clock::now();
      const auto moving = detector.movingPoints(input);
      const auto elapsed = std::chrono::steady_clock::now() - start;
      check(moving.points.empty(), "static points survived history rollover");
      if (i > 50) {
        times.push_back(
            std::chrono::duration<double, std::milli>(elapsed).count());
      }
    }
    std::sort(times.begin(), times.end());
    std::cout << "20 Hz, 1141 static returns, 50 steady frames, median "
              << times[24] << " ms, p95 " << times[47] << " ms\n";
  }

  void smallOcclusion() {
    pure::perception::MDetector detector;
    for (int i = 1; i <= 6; ++i) {
      auto input = frame(i, i == 6 ? 3.7F : 4.F);
      auto& scan = input.registered_scan;
      scan.points.erase(std::remove_if(scan.points.begin(), scan.points.end(),
                                       [](const auto& p) {
                                         return std::abs(p.position.y()) > .24F
                                             || p.position.z() < 0;
                                       }),
                        scan.points.end());
      const auto moving = detector.movingPoints(input);
      if (i < 6) {
        check(moving.points.empty(), "static armor produced moving points");
      } else {
        check(moving.points.size() >= 6 && moving.end_ns == scan.end_ns,
              "0.3 m occlusion missed after 0.5 s history");
      }
    }
  }
}  // namespace

int main() {
  try {
    sparseHistory();
    smallOcclusion();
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
