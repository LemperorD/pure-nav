#pragma once

#include <memory>

#include "slam/filter.hpp"

namespace pure::slam::fastlio2 {
  /**
   * @brief 创建基于 FAST-LIO2 23 维流形 IKFoM 的滤波器实例。
   * @return 独立的滤波器实例，供单条轨迹串行调用。
   */
  std::unique_ptr<detail::Filter> makeFilter();
}  // namespace pure::slam::fastlio2
