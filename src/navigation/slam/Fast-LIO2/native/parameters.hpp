#pragma once

#include "slam/parameters.hpp"

namespace pure::slam::fastlio2 {
  /**
   * @brief 解析并校验 FAST-LIO2 专属的求解器与过程噪声配置段。
   * @param[in] common 已解析的公共 SLAM 参数。
   * @param[in] profile 包含 algorithm、solver 与 noise 的 YAML 节点。
   * @return 填充并校验完成的完整 SLAM 参数。
   * @throws std::invalid_argument 算法名不匹配、包含未知键或取值非法。
   */
  Config loadParameters(Config common, const YAML::Node& profile);
}  // namespace pure::slam::fastlio2
