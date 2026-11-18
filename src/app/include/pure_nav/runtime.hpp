#pragma once
#include "navigation_factory.hpp"
#include <filesystem>
#include <functional>
#include <string>
#include <mutex>

namespace pure::app {
struct NavigationConfig {
  bool mapping{true};
  bool autonomous{false};
  std::string slam_algorithm{"superlio"}, planner_algorithm{"jps_bspline"}, controller_algorithm{"omni_pid"};
  std::filesystem::path prior_map, output_map, backend;
  std::vector<std::filesystem::path> scans;
};
NavigationConfig loadNavigationConfig(const std::filesystem::path& path);
core::PointCloudMap readMap(const std::filesystem::path& path);
void writeMap(const std::filesystem::path& path, const core::PointCloudMap& map);
core::LocalizationInput readScan(const std::filesystem::path& path);

// Adaptation belongs to the selected backend: raw lidar points must never be
// passed directly to ITerrain as though they were deskewed map-frame points.
struct AutonomousModules {
  std::unique_ptr<core::ITerrain> terrain;
  std::unique_ptr<core::IPlan> planner;
  std::unique_ptr<core::IControl> controller;
  std::function<core::NavigationGoal(const core::NavigationState&)> decide;
  std::function<core::TerrainInput(const core::LocalizationInput&,
                                 const core::NavigationState&)> register_scan;
  core::RobotCapability robot;
};
class NavigationRuntime {
public:
  NavigationRuntime(NavigationConfig config, const core::INavigationFactory& slam,
                    AutonomousModules modules = {});
  void process(const core::LocalizationInput& input);
  // Call on an independent periodic worker at controllerFrequency(), even when
  // sensor/decision/planning produce no new snapshots. One process worker and
  // one control worker may run concurrently; each method has a single caller.
  core::ChassisCommand control(core::Timestamp now, double dt);
  double controllerFrequency() const noexcept;
  std::size_t workerCount() const noexcept;
  void saveMap() const;
private:
  mutable std::mutex snapshot_mutex_;
  NavigationConfig config_;
  std::unique_ptr<core::ISlam> slam_;
  AutonomousModules modules_;
  core::NavigationState state_;
  core::TerrainMap terrain_;
  core::Trajectory trajectory_;
  core::NavigationGoal goal_;
  core::PointCloudMap map_;
};
} // namespace pure::app
