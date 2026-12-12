#pragma once

#include <optional>

#include "filter.hpp"

namespace pure::slam::pointlio_new {
  /// @brief 工厂保存的参数快照。仅输出模型需要额外的 IMU 参数。
  struct Parameters {
    Config common;
    std::optional<OutputOptions> output;
  };

  /**
   * @brief 将算法配置与公共几何和时序参数合并，校验后返回独立快照。
   * @throws std::invalid_argument 模型未知、参数越界或存在未识别的键。
   */
  Parameters parseParameters(Config common, const YAML::Node& profile);
}  // namespace pure::slam::pointlio_new
