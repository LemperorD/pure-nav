#pragma once

#include "data/nav_ds.hpp"

namespace pure::planner::detail {
  /// @brief 根据膨胀后的二维代价格构造带符号欧氏距离场，单位 m。
  std::vector<float> signedDistance2D(const std::vector<unsigned char>& costs,
                                      int width, int height, double resolution);
  /**
   * @brief 地面车辆 EGO 风格局部重规划：三维占据查询、引导路径反弹、三次样条。
   * @note 不构造局部 ESDF；未知体素和过期动态预测不放行。
   *       与上游飞行器 EGO-Planner 的动力学和 ROS 接口不兼容。
   */
  core::Trajectory egoLocalPlan(const core::PlanningInput& input,
                                const core::Trajectory& route,
                                core::Timestamp max_age, double speed);
}  // namespace pure::planner::detail
