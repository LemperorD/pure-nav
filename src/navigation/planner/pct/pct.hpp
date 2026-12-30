#pragma once

#include "data/nav_ds.hpp"

namespace pure::planner::detail {
  /**
   * @brief 从同分辨率、水平对齐的体素和地表构建稀疏断层图。
   * @pre 工厂已验证状态、地表布局、车辆能力及目标位姿。
   * @param[in] input 地图系或里程计系规划快照，位置单位 m。
   * @param[in] max_age 允许的观测年龄，ns。
   * @param[out] points 成功时包含精确起终点的三维路径，失败时为空。
   * @return 输入或端点不安全返回 kUnsafe，无连通路径返回 kUnreachable。
   */
  core::PlanStatus pctPath(const core::PlanningInput& input,
                           core::Timestamp max_age,
                           std::vector<core::Vec3d>& points);

  /// @brief 检查三维路线能否交给只支持当前地表层的局部规划器。
  bool onCurrentSurface(const core::PlanningInput& input,
                        const core::Trajectory& route);
}  // namespace pure::planner::detail
