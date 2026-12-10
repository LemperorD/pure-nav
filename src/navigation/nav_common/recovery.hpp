#pragma once

#include <optional>
#include <set>

#include "terrain_guard.hpp"

namespace pure::navigation::detail {
  inline constexpr double kRecoverySpeedMps = .12;

  /**
   * @brief 在已知障碍物膨胀区中寻找沿外法线退出的短直线。
   * @return 最多 1 m 外的安全终点；未知、坑洞、坡度不合格或无出口返回空。
   * @note 只允许与初始已重叠的障碍格相交，逐样本不得增加重叠深度；
   *       控制器必须基于最新地形再次调用，不能据此放行普通轨迹。
   */
  inline std::optional<core::Vec3d> recoveryExit(
      const core::GridMap2D& g, const core::RobotCapability& robot,
      core::Timestamp now, core::Timestamp age, const core::Vec3d& start) {
    if (!g.valid() || !start.allFinite() || !robotValid(robot)) {
      return {};
    }
    TerrainGuard guard(g, robot, now, age);
    if (guard.point(start.x(), start.y())) {
      return {};
    }
    const double radius = .5 * std::hypot(robot.length_m, robot.width_m)
                        + robot.safety_margin_m;
    if (radius > 1 || g.resolution_m > .5) {
      return {};
    }
    std::set<std::size_t> original;
    core::Vec3d normal = core::Vec3d::Zero();
    // Use the same square circumscribed footprint as TerrainGuard. The
    // penetration potential gives an outward normal for corners as well as
    // walls.
    auto overlap = [&](const core::Vec3d& p,
                       bool initial) -> std::optional<double> {
      const double lx = (p.x() - radius - g.origin.x) / g.resolution_m;
      const double ly = (p.y() - radius - g.origin.y) / g.resolution_m;
      const double ux = (p.x() + radius - g.origin.x) / g.resolution_m;
      const double uy = (p.y() + radius - g.origin.y) / g.resolution_m;
      if (lx < 0 || ly < 0 || ux >= g.width || uy >= g.height) {
        return {};
      }
      double potential = 0;
      for (int y = static_cast<int>(ly); y <= static_cast<int>(uy); ++y) {
        for (int x = static_cast<int>(lx); x <= static_cast<int>(ux); ++x) {
          if (guard.cell(x, y)) {
            continue;
          }
          const auto id = static_cast<std::size_t>(y) * g.width + x;
          const auto& c = g.cells[id];
          if (c.type != core::TerrainType::kObstacle
              || c.support != core::GroundSupport::kSupported
              || c.traversal != core::Traversability::kBlocked
              || !std::isfinite(c.ground_z) || c.confidence > 1
              || c.observed_ns > now || c.observed_ns < now - age
              || c.confidence <= 0 || !std::isfinite(c.confidence)) {
            return {};
          }
          if (initial) {
            original.insert(id);
          } else if (!original.count(id)) {
            return {};
          }
          const core::Vec3d delta(
              p.x() - (g.origin.x + (x + .5) * g.resolution_m),
              p.y() - (g.origin.y + (y + .5) * g.resolution_m), 0);
          const double depth = std::max(
              0., radius + g.resolution_m * .5
                      - delta.head<2>().lpNorm<Eigen::Infinity>());
          potential += depth * depth;
          if (initial && delta.head<2>().norm() > 1e-9) {
            normal += delta.normalized() * depth;
          }
        }
      }
      return potential;
    };
    const auto initial = overlap(start, true);
    if (!initial || original.empty() || normal.head<2>().norm() < 1e-9) {
      return {};
    }
    normal.normalize();
    // Search around the estimated normal. A candidate must make immediate
    // progress; a flat potential would authorize sliding into a different wall.
    for (double angle : {0., .15, -.15, .3, -.3, .6, -.6}) {
      const core::Vec3d direction =
          Eigen::AngleAxisd(angle, core::Vec3d::UnitZ()) * normal;
      double previous = *initial;
      const double step = std::min(.025, g.resolution_m * .25);
      bool progress = false;
      for (double distance = step; distance <= 1.; distance += step) {
        const core::Vec3d point = start + direction * distance;
        const auto potential = overlap(point, false);
        if (!potential || *potential > previous + 1e-10) {
          break;
        }
        progress = progress || *potential < *initial - 1e-8;
        previous = *potential;
        if (progress && guard.point(point.x(), point.y())) {
          return point;
        }
      }
    }
    return {};
  }
}  // namespace pure::navigation::detail
