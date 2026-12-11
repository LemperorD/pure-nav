#pragma once

#include "data/nav_ds.hpp"

namespace pure::planner::detail {
  /// @brief 局部避障引导路径的轨迹生成方法。
  enum class LocalTrajectory { kEgo, kMinco };

  /**
   * @brief 地面车辆局部重规划，复用三维占据和动态预测生成避障引导路径。
   * @param[in] input 当前状态、目标和地形快照。
   * @param[in] route 已验证身份与时效的全局路线。
   * @param[in] max_age 占据证据的最大年龄（ns）。
   * @param[in] speed 巡航速度上限（m/s）。
   * @param[in] method EGO 三次样条或 MINCO 五次多项式。
   * @return 复核通过的局部轨迹，或无法安全通行的状态。
   */
  core::Trajectory gridLocalPlan(const core::PlanningInput& input,
                                 const core::Trajectory& route,
                                 core::Timestamp max_age, double speed,
                                 LocalTrajectory method);
}  // namespace pure::planner::detail
