#pragma once

#include "data/nav_ds.hpp"

namespace pure::simulation {
  /**
   * @brief 将单层场景的地面/顶棚射线真值保守体素化，供导航闭环仿真。
   * @note 障碍列全部阻塞，未知列保持未知；不用于验证多层穿越或感知精度。
   * @param surface 物理碰撞场景的地表真值。
   * @param ground 当前支撑面高度，m；覆盖上下各 2 m。
   */
  inline std::shared_ptr<const core::GridMap3D> volumeTruth(
      const core::GridMap2D& surface, double ground) {
    using namespace core;
    auto volume = std::make_shared<GridMap3D>();
    volume->header = surface.header;
    volume->width = surface.width;
    volume->height = surface.height;
    volume->resolution_m = surface.resolution_m;
    volume->depth = static_cast<std::size_t>(
        std::ceil(4. / surface.resolution_m));
    volume->origin = {surface.origin.x, surface.origin.y, ground - 2.};
    volume->cells.resize(volume->width * volume->height * volume->depth,
                         Occupancy::kUnknown);
    for (std::size_t z = 0; z < volume->depth; ++z) {
      for (std::size_t i = 0; i < surface.cells.size(); ++i) {
        const auto& c = surface.cells[i];
        if (!std::isfinite(c.ground_z) || std::isnan(c.clearance_m)) {
          continue;
        }
        const double bottom = volume->origin.z() + z * volume->resolution_m;
        const double top = bottom + volume->resolution_m;
        // Boundary floor voxel is permitted only with explicit support.
        const bool free = c.traversal == Traversability::kTraversable
                       && c.support == GroundSupport::kSupported
                       && top > c.ground_z + 1e-6
                       && top < c.ground_z + c.clearance_m;
        volume->cells[z * surface.cells.size() + i] = free
                                                        ? Occupancy::kFree
                                                        : Occupancy::kOccupied;
      }
    }
    return volume;
  }
}  // namespace pure::simulation
