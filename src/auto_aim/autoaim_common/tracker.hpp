#pragma once

#include <filesystem>
#include <string>

#include "factory/autoaim_factory.hpp"

namespace pure::autoaim {

  /// @brief 返回跟踪模块内部参数路径，不依赖启动目录。
  /// @param algorithm constant_velocity 或 vehicle_ekf。
  std::filesystem::path defaultTrackerConfigPath(
      const std::string& algorithm = "constant_velocity");

  /// @brief 按名称选择跟踪算法，由模块定位自己的内部参数。
  /// @param algorithm constant_velocity 或 vehicle_ekf。
  std::unique_ptr<core::IAutoAimFactory> makeTrackerFactoryFor(
      const std::string& algorithm);

  /// @brief 校验参数并创建持有只读配置快照的跟踪工厂。
  /// @param config_path 跟踪算法内部参数文件。
  std::unique_ptr<core::IAutoAimFactory> makeTrackerFactory(
      const std::filesystem::path& config_path = defaultTrackerConfigPath());

}  // namespace pure::autoaim
