#pragma once
#include <filesystem>
#include <string>

#include "factory/navigation_factory.hpp"

namespace pure::slam {
  /// @brief 返回所选定位算法的内部参数路径，不依赖启动目录。
  /// @param algorithm 已支持的算法名称。
  std::filesystem::path defaultConfigPath(
      const std::string& algorithm = "superlio");
  /// @brief 按算法名创建工厂，并应用进程模式及先验地图。
  /// @param algorithm 已支持的算法名称。
  /// @param mode 建图或定位模式。
  /// @param prior_map 可选先验地图文件。
  std::unique_ptr<core::INavigationFactory> makeFactoryFor(
      const std::string& algorithm,
      core::ISlam::SlamMode mode = core::ISlam::SlamMode::kMapping,
      const std::filesystem::path& prior_map = {});
  /// @brief 校验内部参数并创建持有只读配置快照的工厂。
  /// @param config_path 算法内部参数文件。
  /// @note 工厂创建独立产品，调用方随后执行 init。
  std::unique_ptr<core::INavigationFactory> makeFactory(
      const std::filesystem::path& config_path = defaultConfigPath());
  /// @brief 校验前用进程模式和地图覆盖内部配置的对应字段。
  /// @param config_path 算法内部参数文件。
  /// @param mode 进程选择的建图或定位模式。
  /// @param prior_map 进程选择的先验地图文件。
  std::unique_ptr<core::INavigationFactory> makeFactory(
      const std::filesystem::path& config_path, core::ISlam::SlamMode mode,
      const std::filesystem::path& prior_map);
}  // namespace pure::slam
