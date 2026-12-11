#pragma once

#include "data/nav_ds.hpp"

namespace pure::planner::detail {
  /**
   * @brief 生成穿过引导点的平面 MINCO s=3 轨迹，输出位置与解析速度。
   * @param[in] guide 参考系引导点（m），仅使用 XY。
   * @param[in] velocity 起点参考系速度（m/s），仅使用 XY。
   * @param[in] speed 轨迹速度上限（m/s）。
   * @param[in] horizon 最长输出时间（s）。
   * @param[in] step 相邻采样点的最大弧长（m）。
   * @return 至多覆盖 horizon 的采样前缀；求解或限速失败时为空。
   * @pre 输入有限，speed、horizon 与 step 为正。
   * @note 调用方负责附加地形高度、朝向以及碰撞校验。
   */
  std::vector<core::TrajectoryPoint> sampleMinco(
      const std::vector<core::Vec3d>& guide, const core::Vec3d& velocity,
      double speed, double horizon, double step);
}  // namespace pure::planner::detail
