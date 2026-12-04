#pragma once
#ifdef PURE_NAV_HAS_GAZEBO_SIM
#include "data/nav_ds.hpp"
#include "scene_ray.hpp"

namespace pure::simulation {
  /**
   * @brief 从静态碰撞网格采样 0.2 m 地表法向、坡面和顶棚净空真值。
   * @param ray 已解析的静态场景，调用时改变其查询线段。
   * @param header Map 系时间和会话。
   * @param ground 车辆当前支撑面高度，m，用于选择所在层。
   * @note 无返回保持未知；洞口需要下方支撑与上方顶棚双重证据。
   *       几何真值不代表实时雷达感知精度，洞口仅显示而不授权穿行。
   */
  core::GridMap2D sampleTerrainTruth(SceneRay& ray,
                                     const core::DataHeader& header,
                                     double ground);
}  // namespace pure::simulation
#endif
