#pragma once

#include <filesystem>
#include <string>

#include "factory/autoaim_factory.hpp"

namespace pure::autoaim {

  /// @brief 返回解算模块内部参数路径，不依赖启动目录。
  /// @param algorithm 已支持的解算算法名称。
  std::filesystem::path defaultSolverConfigPath(
      const std::string& algorithm = "gimbal");

  /// @brief 按名称选择解算算法，由模块定位自己的内部参数。
  /// @param algorithm 已支持的解算算法名称。
  std::unique_ptr<core::IAutoAimFactory> makeSolverFactoryFor(
      const std::string& algorithm);

  /// @brief 校验参数并创建持有只读配置快照的解算工厂。
  /// @param config_path 解算算法内部参数文件。
  std::unique_ptr<core::IAutoAimFactory> makeSolverFactory(
      const std::filesystem::path& config_path = defaultSolverConfigPath());

}  // namespace pure::autoaim
