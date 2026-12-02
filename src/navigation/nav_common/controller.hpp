#pragma once
#include <filesystem>
#include <string>

#include "factory/navigation_factory.hpp"

namespace pure::controller {
  /// @brief 返回模块内部参数路径，不依赖启动目录。
  /// @param algorithm 已支持的算法名称。
  std::filesystem::path defaultConfigPath(
      const std::string& algorithm = "omni_pid");
  /// @brief 按名称选择算法，由模块定位自己的内部参数。
  /// @param algorithm 已支持的算法名称。
  std::unique_ptr<core::INavigationFactory> makeFactoryFor(
      const std::string& algorithm);
  /// @brief 校验参数并创建持有只读配置快照的工厂。
  /// @param config_path 算法内部参数文件。
  /// @note 每次创建独立产品，调用方随后执行 init。
  std::unique_ptr<core::INavigationFactory> makeFactory(
      const std::filesystem::path& config_path = defaultConfigPath());
}  // namespace pure::controller
