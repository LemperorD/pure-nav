#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>

#include "nav_common/perception/rog_map.hpp"

namespace {
  using namespace pure;
  void check(bool value) {
    if (!value) {
      throw std::runtime_error("ROG-Map assertion failed");
    }
  }
  template <class F>
  void rejects(F&& f) {
    bool rejected = false;
    try {
      f();
    } catch (const std::invalid_argument&) {
      rejected = true;
    }
    check(rejected);
  }
  core::TerrainInput frame(std::uint64_t sequence, double offset = 0) {
    core::TerrainInput input;
    auto& scan = input.registered_scan;
    scan.header = {static_cast<core::Timestamp>(sequence * 100), sequence, 1,
                   core::Frame::kMap};
    scan.end_ns = scan.header.stamp_ns;
    scan.complete = true;
    core::LidarPoint point;
    point.position = core::Vec3f(offset + 3.1, 0.1, 0.1);
    scan.points.push_back(point);
    input.sensor_pose.position = core::Vec3d(offset + 0.1, 0.1, 0.1);
    input.state.header = scan.header;
    input.state.scan_session = scan.header.session;
    input.state.scan_sequence = scan.header.sequence;
    input.state.state = core::LocalizationState::kTracking;
    return input;
  }
  core::Occupancy at(const core::GridMap3D& map, const core::Vec3d& position) {
    const auto id = ((position - map.origin) / map.resolution_m)
                        .array()
                        .floor()
                        .cast<int>();
    check((id >= 0).all() && id.x() < static_cast<int>(map.width)
          && id.y() < static_cast<int>(map.height)
          && id.z() < static_cast<int>(map.depth));
    return map.cells[(id.z() * map.height + id.y()) * map.width + id.x()];
  }
}  // namespace
int main() {
  try {
    pure::perception::RogMap disabled;
    disabled.update(frame(1));
    check(disabled.distanceSlice(.1).points.empty());
    const auto path = std::filesystem::temp_directory_path()
                    / ("pure-nav-esdf-" + std::to_string(getpid()) + ".yaml");
    auto config = YAML::LoadFile(PURE_NAV_ROG_MAP_CONFIG);
    config["rog_map"]["esdf"]["enable"] = true;
    {
      std::ofstream output(path);
      output << config;
    }
    pure::perception::RogMap map(path);
    std::filesystem::remove(path);
    pure::perception::RogMap independent;
    std::shared_ptr<const pure::core::GridMap3D> grid;
    for (int i = 1; i <= 4; ++i) {
      grid = map.update(frame(i));
    }
    check(grid
          && grid->cells.size() == grid->width * grid->height * grid->depth);
    check(at(*grid, {3.1, .1, .1}) == pure::core::Occupancy::kOccupied);
    check(at(*grid, {1.1, .1, .1}) == pure::core::Occupancy::kFree);
    check(at(*grid, {1.1, 2.1, .1}) == pure::core::Occupancy::kUnknown);
    const auto slice = map.distanceSlice(.1);
    check(slice.complete && !slice.points.empty()
          && slice.points.size() <= 20000);
    check(slice.header.sequence == 4 && slice.header.session == 1);
    bool measured = false;
    for (const auto& p : slice.points) {
      check(std::isfinite(p.intensity));
      if ((p.position - core::Vec3f(1.1, .1, .1)).norm() < .15) {
        check(p.intensity > 1.5 && p.intensity < 2.5);
        measured = true;
      }
    }
    check(measured);
    const auto old_origin = grid->origin;
    auto shifted = map.update(frame(5, 1));
    check(shifted->origin.x() > old_origin.x());
    check(at(*shifted, {3.1, .1, .1}) == pure::core::Occupancy::kOccupied);
    auto other = independent.update(frame(1, 30));
    for (int i = 2; i <= 4; ++i) {
      other = independent.update(frame(i, 30));
    }
    check(at(*other, {33.1, .1, .1}) != pure::core::Occupancy::kUnknown);
    check(at(*grid, {3.1, .1, .1}) == pure::core::Occupancy::kOccupied);
    rejects([&] { map.update(frame(5, 1)); });
    auto invalid = frame(6);
    invalid.registered_scan.header.frame = pure::core::Frame::kLidar;
    rejects([&] { map.update(invalid); });
    invalid = frame(6);
    invalid.registered_scan.points[0].position.x() = NAN;
    rejects([&] { map.update(invalid); });
    auto restarted = frame(1);
    restarted.state.header.session = 2;
    auto reset = map.update(restarted);
    check(at(*reset, {3.1, .1, .1}) == pure::core::Occupancy::kUnknown);
    auto lost = frame(2);
    lost.state.state = pure::core::LocalizationState::kLost;
    check(!map.update(lost));
    check(map.distanceSlice(.1).points.empty());
    check(map.update(frame(1)) != nullptr);
    std::cout << "ROG-Map raycasting, sliding, reset and isolation passed\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
