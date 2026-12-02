#pragma once

#include <filesystem>
#include <string>

#include "factory/autoaim_factory.hpp"

namespace pure::autoaim {

  /// @brief 返回检测模块内部参数路径，不依赖启动目录。
  /// @param algorithm
  /// 检测名称：color_detector、cuda（TensorRT）、onnxruntime、openvino。
  std::filesystem::path defaultDetectorConfigPath(
      const std::string& algorithm = "color_detector");

  /// @brief 按名称选择检测算法，由模块定位自己的内部参数。
  /// @param algorithm
  /// 检测名称：color_detector、cuda（TensorRT）、onnxruntime、openvino。
  std::unique_ptr<core::IAutoAimFactory> makeDetectorFactoryFor(
      const std::string& algorithm);

  /// @brief 校验参数并创建持有只读配置快照的检测工厂。
  /// @param config_path 检测算法内部参数文件。
  std::unique_ptr<core::IAutoAimFactory> makeDetectorFactory(
      const std::filesystem::path& config_path = defaultDetectorConfigPath());

}  // namespace pure::autoaim
