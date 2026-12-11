#pragma once
#include <yaml-cpp/yaml.h>

#include <filesystem>
#include <optional>
#include <string>

#include "factory/navigation_factory.hpp"
namespace pure::slam {
  struct Config {
    core::ISlam::SlamMode mode{core::ISlam::SlamMode::kMapping};
    core::Pose3D initial_pose;
    core::Pose3D
        lidar_in_base;  // IMU measurements must already be in the base frame.
    double gravity_mps2{9.81};
    double voxel_size_m{0.2};
    double index_resolution_m{0.5};  ///< 配准使用的增量空间索引分辨率，m。
    double max_match_distance_m{1.0};
    double plane_tolerance_m{0.1};
    double measurement_variance{0.01};
    double max_imu_gap_s{0.05};
    std::size_t min_matches{6};
    std::size_t max_map_points{200000};
    int iterations{4};
    double convergence_epsilon{1e-3};
    double gyro_variance{1e-4};
    double acceleration_variance{1e-2};
    double gyro_bias_variance{1e-6};
    double acceleration_bias_variance{1e-6};
    double initial_covariance{1.0};
    double plane_eigenvalue_ratio{0.1};
    core::Timestamp validity_ns{100000000};
    std::filesystem::path prior_map_path;
  };
}  // namespace pure::slam
namespace pure::slam::detail {
  struct FileParameters {
    std::string algorithm;
    Config common;
    YAML::Node profile;
  };
  FileParameters loadParameters(
      const std::filesystem::path& path,
      std::optional<core::ISlam::SlamMode> mode = std::nullopt,
      std::optional<std::filesystem::path> prior = std::nullopt);
  void validateParameters(const Config& config);
  core::PointCloudMap loadPriorMap(const std::filesystem::path& path);
}  // namespace pure::slam::detail
