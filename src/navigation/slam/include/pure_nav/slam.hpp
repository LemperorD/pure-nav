#pragma once
#include "navigation_factory.hpp"
#include <string_view>

namespace pure::slam {
enum class Algorithm { kSuperLio, kPointLio, kFasterLio };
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
class LioSlam : public core::ISlam {
public:
  ~LioSlam() override;
  LioSlam(LioSlam&&) noexcept;
  LioSlam& operator=(LioSlam&&) noexcept;
  void init() override;
  double getFreq() const noexcept override { return 0; }
  SlamMode getMode() const noexcept override;
  void setMode(SlamMode mode) override;
  void setPriorMap(const core::PointCloudMap& prior) override;
  core::NavigationState localize(const core::LocalizationInput& input) override;
  core::PointCloudMap map(const core::LocalizationInput& input) override;
protected:
  explicit LioSlam(Algorithm algorithm, Config config);
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
class SuperLio final : public LioSlam {
public:
  explicit SuperLio(Config config = {}) : LioSlam(Algorithm::kSuperLio, std::move(config)) {}
};
class PointLio final : public LioSlam {
public:
  explicit PointLio(Config config = {}) : LioSlam(Algorithm::kPointLio, std::move(config)) {}
};
class FasterLio final : public LioSlam {
public:
  explicit FasterLio(Config config = {}) : LioSlam(Algorithm::kFasterLio, std::move(config)) {}
};
// Uses the project's existing ConcreteFactory, including its configuration callback.
std::unique_ptr<core::INavigationFactory> makeFactory(std::string_view name, Config config = {});
} // namespace pure::slam
