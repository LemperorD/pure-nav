#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <filesystem>
#include <iostream>
#include <limits>

#include "debug_snapshot.hpp"

int main() {
  const auto directory = std::filesystem::temp_directory_path()
                       / ("pure-nav-snapshot-" + std::to_string(getpid()));
  try {
    const auto path = directory / "state.json";
    pure::core::NavigationState state;
    state.header.session = 18446744073709551615ULL;
    state.pose.position.x() = std::numeric_limits<double>::quiet_NaN();
    pure::ui::writeDebugSnapshot(path, state, {}, {}, {});
    auto data = YAML::LoadFile(path.string());
    if (data["state"]["session"].as<std::string>() != "18446744073709551615"
        || !data["state"]["position"][0].IsNull()
        || data["version"].as<int>() != 1) {
      throw std::runtime_error("invalid JSON numeric encoding");
    }
    state.header.sequence = 42;
    pure::ui::writeDebugSnapshot(path, state, {}, {}, {});
    data = YAML::LoadFile(path.string());
    if (data["state"]["sequence"].as<int>() != 42
        || std::distance(std::filesystem::directory_iterator(directory),
                         std::filesystem::directory_iterator{})
               != 1) {
      throw std::runtime_error(
          "atomic replacement left wrong frame or temp files");
    }
    auto volume = std::make_shared<pure::core::GridMap3D>();
    volume->header.frame = pure::core::Frame::kMap;
    volume->width = 3;
    volume->height = 1;
    volume->depth = 1;
    volume->origin = {1, 2, 3};
    volume->resolution_m = .2;
    volume->cells = {pure::core::Occupancy::kUnknown,
                     pure::core::Occupancy::kFree,
                     pure::core::Occupancy::kOccupied};
    pure::ui::SnapshotExtras extras;
    extras.occupancy = volume;
    extras.accepts_goals = true;
    extras.goal.task_id = 42;
    extras.goal_status = "accepted";
    pure::ui::writeDebugSnapshot(path, state, {}, {}, {}, extras);
    data = YAML::LoadFile(path.string());
    if (data["occupancy"]["points"].size() != 1
        || std::abs(data["occupancy"]["points"][0][0].as<double>() - 1.5) > 1e-8
        || !data["accepts_goals"].as<bool>()
        || data["goal"]["task_id"].as<int>() != 42) {
      throw std::runtime_error("invalid occupancy or goal snapshot");
    }
    std::filesystem::remove_all(directory);
    return 0;
  } catch (const std::exception& error) {
    std::filesystem::remove_all(directory);
    std::cerr << error.what() << '\n';
    return 1;
  }
}
