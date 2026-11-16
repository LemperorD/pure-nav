#pragma once
#include "navigation_factory.hpp"
#include <string_view>

namespace pure::slam {
struct Config {
  core::ISlam::SlamMode mode{core::ISlam::SlamMode::kMapping};
  core::Pose3D initial_pose;
  core::Pose3D lidar_in_base; // IMU measurements must already be in the base frame.
  double gravity_mps2{9.81};
  double voxel_size_m{0.2};
  double max_match_distance_m{1.0};
  double plane_tolerance_m{0.1};
  double measurement_variance{0.01};
  double max_imu_gap_s{0.05};
  std::size_t min_matches{6};
  std::size_t max_map_points{200000};
  int iterations{4};
};
// Concrete products and factories are private to each algorithm directory.
std::unique_ptr<core::INavigationFactory> makeFactory(std::string_view name, Config config = {});
}
