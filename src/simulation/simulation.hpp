#pragma once

#include <filesystem>
#include <string>

#include "factory/simulation_factory.hpp"

namespace pure::simulation {
  struct GazeboClassicConfig {
    std::filesystem::path world;
    std::string model{"robot"};
    double step_size_s{0.001};
  };

  std::filesystem::path defaultConfigPath();
  /// @brief 严格校验配置及世界文件路径，不初始化 Gazebo。
  GazeboClassicConfig loadConfig(
      const std::filesystem::path& path = defaultConfigPath());
  void validateConfig(const GazeboClassicConfig& config);
  bool gazeboClassicAvailable() noexcept;
  std::unique_ptr<core::ISimulationFactory> makeFactory(
      const std::filesystem::path& path = defaultConfigPath());
}  // namespace pure::simulation
