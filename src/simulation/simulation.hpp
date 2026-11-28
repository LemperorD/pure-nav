#pragma once

#include <filesystem>
#include <string>

#include "factory/simulation_factory.hpp"

namespace pure::simulation {
  /// @brief 两种 Gazebo 后端共用的同步仿真配置。
  struct SimulationConfig {
    std::filesystem::path world;            ///< 解析后的世界 SDF 文件路径。
    std::string model{"robot"};             ///< 被控制的模型名称。
    double step_size_s{0.001};              ///< 物理步长，单位秒。
    std::string backend{"gazebo_classic"};  ///< gazebo_classic 或 gazebosim。
    double base_height_m{.15};  ///< 模型原点到足底的垂直距离，单位 m。
    std::string lidar_link;  ///< Gazebo Sim 扫描原点 link；空时使用虚拟挂载。
  };

  using GazeboClassicConfig = SimulationConfig;
  using GazeboSimConfig = SimulationConfig;

  /// @brief 默认原场地 Gazebo Sim 配置的绝对路径。
  std::filesystem::path defaultConfigPath();
  /// @brief 严格校验配置及世界文件路径，不初始化 Gazebo。
  GazeboClassicConfig loadConfig(
      const std::filesystem::path& path = defaultConfigPath());
  /// @brief 校验世界文件、模型名、步长和足底偏移；不加载物理世界。
  void validateConfig(const GazeboClassicConfig& config);
  /// @brief 当前构建是否包含 Gazebo Sim SDK。
  bool gazeboSimAvailable() noexcept;
  bool gazeboClassicAvailable() noexcept;
  std::unique_ptr<core::ISimulationFactory> makeFactory(
      const std::filesystem::path& path = defaultConfigPath());
}  // namespace pure::simulation
