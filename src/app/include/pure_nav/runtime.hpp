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
  double decision_hz{10}, global_planning_hz{5}, local_planning_hz{50};
};
NavigationConfig loadNavigationConfig(const std::filesystem::path& path);
core::PointCloudMap readMap(const std::filesystem::path& path);
void writeMap(const std::filesystem::path& path, const core::PointCloudMap& map);
core::LocalizationInput readScan(const std::filesystem::path& path);

// Adaptation belongs to the selected backend: raw lidar points must never be
// passed directly to ITerrain as though they were deskewed map-frame points.
struct AutonomousModules {
  std::unique_ptr<core::ITerrain> terrain;
  std::unique_ptr<core::IPlan> planner; // exclusively global planning
  std::unique_ptr<core::IPlan> local_planner; // independent instance, no shared mutable algorithm state
  // Optional sensor-frame preprocessing. Must preserve scan identity/timing and IMU.
  // Runs concurrently with SLAM; must not access SLAM or register_scan resources.
  std::function<core::LocalizationInput(const core::LocalizationInput&)> preprocess;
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
  // Each stage has exactly one caller; different stages may run concurrently.
  // process() is the serial replay/test convenience path; never mix it with stages.
  core::NavigationState localize(const core::LocalizationInput& input);
  core::LocalizationInput preprocess(const core::LocalizationInput& input);
  void perceive(const core::LocalizationInput& input, const core::NavigationState& state);
  void decide();
  void planGlobal();
  void planLocal();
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
  core::Trajectory global_route_;
  core::Timestamp perception_floor_{std::numeric_limits<core::Timestamp>::min()};
  std::uint64_t state_epoch_{0}, goal_epoch_{0}, terrain_epoch_{0};
  bool planningInput(core::PlanningInput& input) const;
  core::PointCloudMap map_;
};
} // namespace pure::app
