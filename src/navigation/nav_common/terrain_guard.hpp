#pragma once
#include <algorithm>
#include <climits>

#include "factory/navigation_factory.hpp"

namespace pure::navigation::detail {
  using namespace core;
  inline bool poseValid(const Pose3D& p) {
    return p.position.allFinite() && p.orientation.coeffs().allFinite()
        && std::abs(p.orientation.norm() - 1) < 1e-6;
  }
  inline double yaw(const Pose3D& p) {
    const auto r = p.orientation.toRotationMatrix();
    return std::atan2(r(1, 0), r(0, 0));
  }
  inline bool fresh(const DataHeader& h, Timestamp until, Timestamp now) {
    return h.stamp_ns <= now && now < until;
  }
  inline bool robotValid(const RobotCapability& r) {
    if (!r.configured) {
      return false;
    }
    for (double v : {r.length_m, r.width_m, r.height_m, r.max_speed_mps,
                     r.max_yaw_rate_rps}) {
      if (!std::isfinite(v) || v <= 0) {
        return false;
      }
    }
    for (double v : {r.safety_margin_m, r.max_uphill_rad, r.max_downhill_rad,
                     r.max_cross_slope_rad, r.max_step_up_m, r.max_drop_down_m,
                     r.max_gap_m}) {
      if (!std::isfinite(v) || v < 0) {
        return false;
      }
    }
    return true;
  }
  inline bool snapshotValid(const NavigationState& s, const TerrainMap& t,
                            const RobotCapability& r, Timestamp now) {
    return now >= 0
        && now <= std::numeric_limits<Timestamp>::max() - 60000000000LL
        && robotValid(r) && poseValid(s.pose) && s.linear_velocity.allFinite()
        && s.angular_velocity.allFinite()
        && s.state == LocalizationState::kTracking
        && (s.header.frame == Frame::kMap || s.header.frame == Frame::kOdom)
        && s.header.frame == t.surface.header.frame
        && t.status == DataStatus::kValid && t.surface.valid()
        && t.surface.cells.size() <= INT_MAX
        && fresh(s.header, s.valid_until_ns, now)
        && fresh(t.surface.header, t.surface.valid_until_ns, now);
  }
  // A circumscribed footprint and the strictest slope limit deliberately reject
  // uncertain geometry. This planar backend does not infer multi-level
  // passages.
  class TerrainGuard {
  public:
    TerrainGuard(const GridMap2D& grid, const RobotCapability& robot,
                 Timestamp now, Timestamp max_age, bool circular = false)
        : g(grid), r(robot), now_(now), age_(max_age), circular_(circular) {
    }
    bool cell(int x, int y) const {
      if (x < 0 || y < 0 || x >= static_cast<int>(g.width)
          || y >= static_cast<int>(g.height)) {
        return false;
      }
      const auto& c = g.cells[static_cast<std::size_t>(y) * g.width + x];
      if (c.support != GroundSupport::kSupported
          || c.traversal != Traversability::kTraversable
          || (c.type != TerrainType::kFlat && c.type != TerrainType::kSlope
              && c.type != TerrainType::kStep)
          || c.observed_ns > now_ || c.observed_ns < now_ - age_) {
        return false;
      }
      if (!std::isfinite(c.ground_z) || !c.normal.allFinite()
          || c.normal.z() <= 0 || std::abs(c.normal.norm() - 1) > 1e-3
          || !std::isfinite(c.confidence) || c.confidence <= 0
          || c.confidence > 1 || !std::isfinite(c.traversal_cost)
          || c.traversal_cost < 0) {
        return false;
      }
      for (double v :
           {c.slope_rad, c.roughness_m, c.step_up_m, c.drop_down_m}) {
        if (!std::isfinite(v) || v < 0) {
          return false;
        }
      }
      const double slope_limit = std::min(
          {r.max_uphill_rad, r.max_downhill_rad, r.max_cross_slope_rad});
      return c.slope_rad <= slope_limit
          && std::acos(std::clamp(c.normal.z(), -1.0, 1.0)) <= slope_limit
          && c.step_up_m <= r.max_step_up_m
          && c.drop_down_m <= r.max_drop_down_m && !std::isnan(c.clearance_m)
          && c.clearance_m >= r.height_m + r.safety_margin_m;
    }
    // circular=false 保留历史外接方形包络以维持既有轨迹稳定性；
    // circular=true 使用与任意航向一致的圆盘包络，半径不额外膨胀。
    bool point(double x, double y) const {
      if (!std::isfinite(x) || !std::isfinite(y)) {
        return false;
      }
      const double radius = .5 * std::hypot(r.length_m, r.width_m)
                          + r.safety_margin_m;
      const double lx = (x - radius - g.origin.x) / g.resolution_m;
      const double ly = (y - radius - g.origin.y) / g.resolution_m;
      const double ux = (x + radius - g.origin.x) / g.resolution_m;
      const double uy = (y + radius - g.origin.y) / g.resolution_m;
      if (lx < 0 || ly < 0 || ux >= g.width || uy >= g.height) {
        return false;
      }
      for (int iy = static_cast<int>(ly); iy <= static_cast<int>(uy); ++iy) {
        for (int ix = static_cast<int>(lx); ix <= static_cast<int>(ux); ++ix) {
          if (circular_) {
            const double cell_x = g.origin.x + ix * g.resolution_m;
            const double cell_y = g.origin.y + iy * g.resolution_m;
            const double dx = x < cell_x ? cell_x - x
                                         : (x > cell_x + g.resolution_m
                                                ? x - cell_x - g.resolution_m
                                                : 0.);
            const double dy = y < cell_y ? cell_y - y
                                         : (y > cell_y + g.resolution_m
                                                ? y - cell_y - g.resolution_m
                                                : 0.);
            // 任意航向包络是圆盘；跳过圆盘外仅被外接正方形角点碰到的
            // 地形格。
            if (dx * dx + dy * dy > radius * radius) {
              continue;
            }
          }
          if (!cell(ix, iy)) {
            return false;
          }
        }
      }
      return true;
    }
    bool segment(const Vec3d& a, const Vec3d& b) const {
      if (!a.allFinite() || !b.allFinite() || !point(a.x(), a.y())
          || !point(b.x(), b.y())) {
        return false;
      }
      const double distance = (b - a).head<2>().norm();
      const double count = std::ceil(distance / (g.resolution_m * .25));
      if (!std::isfinite(count) || count > INT_MAX) {
        return false;
      }
      const int steps = std::max(1, static_cast<int>(count));
      for (int i = 0; i <= steps; ++i) {
        const Vec3d p = a + (b - a) * (static_cast<double>(i) / steps);
        if (!point(p.x(), p.y())) {
          return false;
        }
      }
      return true;
    }

  private:
    const GridMap2D& g;
    const RobotCapability& r;
    Timestamp now_, age_;
    bool circular_{false};
  };
}  // namespace pure::navigation::detail
