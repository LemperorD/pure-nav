#pragma once

#include <functional>
#include <vector>

#include "data/type_alias.hpp"

namespace pure::planner::detail {
  /**
   * @brief 对地面车辆的引导路径执行 EGO 反弹平滑，输出三次 B 样条的采样点。
   * @param[in] guide 已通过碰撞检查的非空引导路径，单位 m。
   * @param[in] resolution 栅格分辨率，单位 m。
   * @param[in] point_free 检查单点的碰撞约束，用于查找反弹方向。
   * @param[in] path_free 检查采样点及其连接线段的碰撞约束。
   * @return 通过检查的样条采样，或原引导路径。
   */
  std::vector<core::Vec3d> egoSmoothPath(
      const std::vector<core::Vec3d>& guide, double resolution,
      const std::function<bool(const core::Vec3d&)>& point_free,
      const std::function<bool(const std::vector<core::Vec3d>&)>& path_free);
}  // namespace pure::planner::detail
