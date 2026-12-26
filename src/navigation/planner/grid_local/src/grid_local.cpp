#include "grid_local/grid_local.hpp"

#include <algorithm>
#include <climits>
#include <limits>

#include "ego_planner/ego_planner.hpp"
#include "grid_esdf/grid_esdf.hpp"
#include "jps_planner/jps_algorithm.hpp"
#include "minco/minco.hpp"
#include "nav_common/dynamic_forecast.hpp"
#include "nav_common/terrain_guard.hpp"

namespace pure::planner::detail {
  namespace {
    using namespace core;
    using namespace navigation::detail;

    class VolumeGuard {
    public:
      VolumeGuard(const PlanningInput& in, Timestamp age, bool legacy)
          : in_(in),
            terrain_(in.terrain.surface, in.robot, in.state.header.stamp_ns,
                     age),
            legacy_(legacy) {
        const auto* v = in.terrain.volume.get();
        valid_ = v && v->width && v->height && v->depth && v->width <= INT_MAX
              && v->height <= INT_MAX && v->depth <= INT_MAX
              && v->origin.allFinite() && std::isfinite(v->resolution_m)
              && v->resolution_m > 0 && v->width <= SIZE_MAX / v->height
              && v->width * v->height <= SIZE_MAX / v->depth
              && v->cells.size() == v->width * v->height * v->depth
              && v->header.frame == in.state.header.frame
              && v->header.session == in.terrain.surface.header.session
              && v->header.stamp_ns <= in.state.header.stamp_ns
              && v->header.stamp_ns >= in.state.header.stamp_ns - age;
        if (!valid_) {
          invalid_.reason = PlanRejectReason::kVolumeGuardInput;
          invalid_.detail = PlanRejectReason::kVolumeGuardInput;
          invalid_.position = in.state.pose.position;
        }
        for (const auto& o : in.terrain.dynamic_obstacles) {
          const bool obstacle_valid =
              o.position.allFinite() && o.velocity.allFinite()
              && std::isfinite(o.radius_m) && o.radius_m > 0
              && o.header.frame == in.state.header.frame
              && o.header.session == in.state.header.session
              && fresh(o.header, o.valid_until_ns, in.state.header.stamp_ns);
          if (!obstacle_valid && invalid_.reason == PlanRejectReason::kNone) {
            invalid_.reason = PlanRejectReason::kDynamicGuard;
            invalid_.detail = PlanRejectReason::kDynamicGuard;
            invalid_.position = in.state.pose.position;
          }
          valid_ = valid_ && obstacle_valid;
        }
        prediction_ = buildDynamicPrediction(in.terrain.dynamic_obstacles,
                                             in.state.header.stamp_ns);
        if (!prediction_.valid && invalid_.reason == PlanRejectReason::kNone) {
          invalid_.reason = PlanRejectReason::kDynamicGuard;
          invalid_.detail = PlanRejectReason::kDynamicGuard;
          invalid_.position = in.state.pose.position;
        }
        valid_ = valid_ && prediction_.valid;
      }
      bool valid() const {
        return valid_;
      }
      const PlanDiagnostic& diagnostic() const noexcept {
        return invalid_;
      }
      // 与任意航向圆盘包络一致的地形检查：只看落在圆盘内的地形格，
      // 避免外接轴对齐正方形在斜角处多包住无碰撞的障碍格。
      bool terrainPoint(const Vec3d& p, PlanDiagnostic* why = nullptr) const {
        const auto& surface = in_.terrain.surface;
        const double radius =
            .5 * std::hypot(in_.robot.length_m, in_.robot.width_m)
            + in_.robot.safety_margin_m;
        PlanDiagnostic result;
        result.reason = PlanRejectReason::kTerrainGuard;
        result.detail = PlanRejectReason::kTerrainGuard;
        result.position = p;
        if (!std::isfinite(p.x()) || !std::isfinite(p.y())) {
          if (why) {
            *why = result;
          }
          return false;
        }
        const double lx = (p.x() - radius - surface.origin.x)
                        / surface.resolution_m;
        const double ly = (p.y() - radius - surface.origin.y)
                        / surface.resolution_m;
        const double ux = (p.x() + radius - surface.origin.x)
                        / surface.resolution_m;
        const double uy = (p.y() + radius - surface.origin.y)
                        / surface.resolution_m;
        if (lx < 0 || ly < 0 || ux >= surface.width || uy >= surface.height) {
          if (why) {
            *why = result;
          }
          return false;
        }
        for (int iy = static_cast<int>(ly); iy <= static_cast<int>(uy); ++iy) {
          for (int ix = static_cast<int>(lx); ix <= static_cast<int>(ux);
               ++ix) {
            const double cell_x = surface.origin.x + ix * surface.resolution_m;
            const double cell_y = surface.origin.y + iy * surface.resolution_m;
            const double dx = p.x() < cell_x
                                ? cell_x - p.x()
                                : (p.x() > cell_x + surface.resolution_m
                                       ? p.x() - cell_x - surface.resolution_m
                                       : 0.);
            const double dy = p.y() < cell_y
                                ? cell_y - p.y()
                                : (p.y() > cell_y + surface.resolution_m
                                       ? p.y() - cell_y - surface.resolution_m
                                       : 0.);
            if (dx * dx + dy * dy > radius * radius) {
              continue;
            }
            if (!terrain_.cell(ix, iy)) {
              result.index = static_cast<std::size_t>(iy) * surface.width
                           + static_cast<std::size_t>(ix);
              const auto& cell = surface.cells[result.index];
              result.position = {
                  surface.origin.x + (ix + .5) * surface.resolution_m,
                  surface.origin.y + (iy + .5) * surface.resolution_m,
                  std::isfinite(cell.ground_z) ? cell.ground_z : p.z()};
              if (why) {
                *why = result;
              }
              return false;
            }
          }
        }
        return true;
      }
      bool point(const Vec3d& p, PlanDiagnostic* why = nullptr) const {
        if (!valid_) {
          if (why) {
            *why = invalid_;
          }
          return false;
        }
        if (legacy_) {
          if (!terrain_.point(p.x(), p.y())) {
            if (why) {
              why->reason = PlanRejectReason::kTerrainGuard;
              why->detail = PlanRejectReason::kTerrainGuard;
              why->position = p;
              why->index = 0;
            }
            return false;
          }
        } else if (!terrainPoint(p, why)) {
          return false;
        }
        const auto& v = *in_.terrain.volume;
        const auto& r = in_.robot;
        const auto& g = in_.terrain.surface;
        // 兼容路径保留外接轴对齐正方形与四分之一体素扫掠余量；现代路径
        // 使用任意航向圆盘包络，地形与体素统一使用同一外接圆半径，
        // 消除方形角点与额外 0.05 m 环带造成的误拒；扫掠连续性由线段
        // 的 1/4 体素采样和机器人自身安全裕度保证。
        const double base_radius = .5 * std::hypot(r.length_m, r.width_m)
                                 + r.safety_margin_m;
        const double radius = legacy_ ? base_radius + .25 * v.resolution_m
                                      : base_radius;
        const double ax = (p.x() - radius - v.origin.x()) / v.resolution_m;
        const double ay = (p.y() - radius - v.origin.y()) / v.resolution_m;
        const double bx = (p.x() + radius - v.origin.x()) / v.resolution_m;
        const double by = (p.y() + radius - v.origin.y()) / v.resolution_m;
        if (ax < 0 || ay < 0 || bx >= v.width || by >= v.height) {
          if (why) {
            why->reason = PlanRejectReason::kVolumeGuardBounds;
            why->detail = PlanRejectReason::kVolumeGuardBounds;
            why->position = p;
            why->index = 0;
          }
          return false;
        }
        for (int y = int(ay); y <= int(by); ++y) {
          for (int x = int(ax); x <= int(bx); ++x) {
            const double cell_x = v.origin.x()
                                + static_cast<double>(x) * v.resolution_m;
            const double cell_y = v.origin.y()
                                + static_cast<double>(y) * v.resolution_m;
            const double dx = p.x() < cell_x
                                ? cell_x - p.x()
                                : (p.x() > cell_x + v.resolution_m
                                       ? p.x() - cell_x - v.resolution_m
                                       : 0.);
            const double dy = p.y() < cell_y
                                ? cell_y - p.y()
                                : (p.y() > cell_y + v.resolution_m
                                       ? p.y() - cell_y - v.resolution_m
                                       : 0.);
            // 仅保留与车体圆盘相交的体素，避免方形角点外扩误拒。
            if (!legacy_ && dx * dx + dy * dy > radius * radius) {
              continue;
            }
            double ground;
            if (legacy_) {
              const std::size_t column = static_cast<std::size_t>(
                  (p.x() - g.origin.x) / g.resolution_m);
              const std::size_t row = static_cast<std::size_t>(
                  (p.y() - g.origin.y) / g.resolution_m);
              ground = g.at(column, row).ground_z;
            } else {
              // 每个足迹列按自身地形高程确定竖直检查区间，避免斜坡上
              // 用中心点高程检查相邻高地格时把地下体素误判为碰撞。
              const double col_f = std::floor(
                  (cell_x + .5 * v.resolution_m - g.origin.x) / g.resolution_m);
              const double row_f = std::floor(
                  (cell_y + .5 * v.resolution_m - g.origin.y) / g.resolution_m);
              if (!std::isfinite(col_f) || !std::isfinite(row_f) || col_f < 0.
                  || row_f < 0. || col_f >= static_cast<double>(g.width)
                  || row_f >= static_cast<double>(g.height)) {
                if (why) {
                  why->reason = PlanRejectReason::kTerrainGuard;
                  why->detail = PlanRejectReason::kTerrainGuard;
                  why->position = p;
                  why->index = 0;
                }
                return false;
              }
              ground = g.at(static_cast<std::size_t>(col_f),
                            static_cast<std::size_t>(row_f))
                           .ground_z;
            }
            if (!std::isfinite(ground)) {
              if (why) {
                why->reason = PlanRejectReason::kTerrainGuard;
                why->detail = PlanRejectReason::kTerrainGuard;
                why->position = p;
                why->index = 0;
              }
              return false;
            }
            const int z_low = static_cast<int>(
                std::floor((ground + .01 - v.origin.z()) / v.resolution_m));
            const int z_high = static_cast<int>(std::floor(
                (ground + r.height_m + r.safety_margin_m - v.origin.z())
                / v.resolution_m));
            if (z_low < 0 || z_high >= static_cast<int>(v.depth)) {
              if (why) {
                why->reason = PlanRejectReason::kVolumeGuardBounds;
                why->detail = PlanRejectReason::kVolumeGuardBounds;
                why->position = p;
                why->index = 0;
              }
              return false;
            }
            for (int z = z_low; z <= z_high; ++z) {
              const auto index = (std::size_t(z) * v.height + y) * v.width + x;
              if (v.cells[index] != Occupancy::kFree) {
                if (why) {
                  why->reason = v.cells[index] == Occupancy::kOccupied
                                  ? PlanRejectReason::kVolumeGuardOccupied
                                  : PlanRejectReason::kVolumeGuardUnknown;
                  why->detail = why->reason;
                  why->position = p;
                  why->index = index;
                }
                return false;
              }
            }
          }
        }
        return true;
      }
      bool segment(const Vec3d& a, const Vec3d& b,
                   PlanDiagnostic* why = nullptr) const {
        const double resolution = std::min(in_.terrain.surface.resolution_m,
                                           in_.terrain.volume->resolution_m);
        const int count = std::max(
            1, int(std::ceil((b - a).norm() / (.25 * resolution))));
        for (int i = 0; i <= count; ++i) {
          PlanDiagnostic failed;
          if (!point(a + (b - a) * (double(i) / count), &failed)) {
            if (why) {
              *why = failed;
            }
            return false;
          }
        }
        if (legacy_ && !terrain_.segment(a, b)) {
          if (why) {
            why->reason = PlanRejectReason::kTerrainGuard;
            why->detail = PlanRejectReason::kTerrainGuard;
            why->position = b;
            why->index = 0;
          }
          return false;
        }
        return true;
      }
      // 检查点在相对时刻 time_s 是否避开所有已预测障碍；缺帧视为不自由。
      // 距离门控：障碍在 time_s 内即使以最高速度也够不到车体时直接跳过，
      // 只有“相关”障碍才参与碰撞与预测覆盖判断，避免远处失联航迹拖垮局部时域。
      bool dynamicFreeAt(const Vec3d& p, double time_s,
                         double sample_margin = 0.,
                         PlanDiagnostic* why = nullptr) const {
        if (!valid_ || !prediction_.covers(time_s)) {
          if (why) {
            if (!valid_ && invalid_.reason != PlanRejectReason::kNone) {
              *why = invalid_;
            } else {
              why->reason = PlanRejectReason::kDynamicGuard;
              why->detail = PlanRejectReason::kDynamicGuard;
              why->position = p;
              why->index = 0;
            }
          }
          return false;
        }
        const auto& obstacles = prediction_.frames.front().obstacles;
        if (obstacles.empty()) {
          return true;
        }
        Vec3d center = p;
        center.z() += .5 * in_.robot.height_m;
        const double body = .5
                              * std::sqrt(
                                  in_.robot.length_m * in_.robot.length_m
                                  + in_.robot.width_m * in_.robot.width_m
                                  + in_.robot.height_m * in_.robot.height_m)
                          + in_.robot.safety_margin_m;
        const double reach = prediction_.max_speed_mps * time_s;
        for (std::size_t i = 0; i < obstacles.size(); ++i) {
          Vec3d predicted;
          double radius_m = 0.;
          if (!prediction_.positionAt(i, time_s, predicted)
              || !prediction_.radiusAt(i, time_s, radius_m)) {
            if (why) {
              why->reason = PlanRejectReason::kDynamicGuard;
              why->detail = PlanRejectReason::kDynamicGuard;
              why->position = p;
              why->index = i;
            }
            return false;
          }
          const double distance = (center - predicted).norm();
          if (distance > radius_m + body + reach + sample_margin) {
            continue;
          }
          if (distance <= body + radius_m + sample_margin) {
            if (why) {
              why->reason = PlanRejectReason::kDynamicGuard;
              why->detail = PlanRejectReason::kDynamicGuard;
              why->position = p;
              why->index = i;
            }
            return false;
          }
        }
        return true;
      }
      // 检查点在当前时刻是否避开障碍，供局部栅格搜索使用。
      bool dynamicFreeNow(const Vec3d& p, PlanDiagnostic* why = nullptr) const {
        return dynamicFreeAt(p, 0., 0., why);
      }
      // 保留到 horizon 的避障检查，用于原地保持或到达判定。采样覆盖
      // [0, horizon]；预测期限不足时按已覆盖时长复核，而不是直接拒绝，
      // 由调用方据此缩短持有期限并按比例限速。
      bool dynamicFree(const Vec3d& p, double horizon,
                       double sample_margin = 0.,
                       PlanDiagnostic* why = nullptr) const {
        if (!valid_ || horizon < 0) {
          if (why) {
            if (!valid_ && invalid_.reason != PlanRejectReason::kNone) {
              *why = invalid_;
            } else {
              why->reason = PlanRejectReason::kDynamicGuard;
              why->detail = PlanRejectReason::kDynamicGuard;
              why->position = p;
              why->index = 0;
            }
          }
          return false;
        }
        horizon = std::min(horizon, prediction_.horizon_s);
        const double step = prediction_.step_s > 0 ? prediction_.step_s : .05;
        for (double time_s = 0.; time_s <= horizon + 1e-9; time_s += step) {
          if (!dynamicFreeAt(p, std::min(time_s, horizon), sample_margin,
                             why)) {
            return false;
          }
        }
        return dynamicFreeAt(p, horizon, sample_margin, why);
      }
      // 预测时间轴覆盖到该相对时刻；更远的位置不在本轮局部执行范围内。
      double predictionHorizon() const noexcept {
        return prediction_.horizon_s;
      }

    private:
      const PlanningInput& in_;
      TerrainGuard terrain_;
      DynamicPrediction prediction_;
      bool valid_{false};
      bool legacy_{true};
      PlanDiagnostic invalid_;
    };
  }  // namespace

  namespace {
    Trajectory localPlanImpl(const PlanningInput& in, const Trajectory& route,
                             Timestamp max_age, double speed,
                             LocalTrajectory method, NeuPanSolver* solver,
                             const MppiConfig& mppi,
                             const MincoOptConfig& minco_opt, bool legacy) {
      Trajectory out;
      const auto now = in.state.header.stamp_ns;
      const auto reject =
          [&](PlanRejectReason reason, const Vec3d& position, std::size_t index,
              PlanRejectReason detail = PlanRejectReason::kNone) {
            out.diagnostic.reason = reason;
            out.diagnostic.detail = detail == PlanRejectReason::kNone ? reason
                                                                      : detail;
            out.diagnostic.position = position;
            out.diagnostic.index = index;
            return out;
          };
      const auto rejectWith =
          [&](const PlanDiagnostic& diagnostic,
              PlanRejectReason reason = PlanRejectReason::kNone) {
            out.diagnostic = diagnostic;
            if (reason != PlanRejectReason::kNone) {
              out.diagnostic.reason = reason;
            }
            return out;
          };
      if (!snapshotValid(in.state, in.terrain, in.robot, now)) {
        return reject(PlanRejectReason::kInvalidInput, in.state.pose.position,
                      0);
      }
      if (!in.motion.valid() || !poseValid(in.goal.target)
          || !std::isfinite(in.goal.position_tolerance_m)
          || in.goal.position_tolerance_m < 0
          || !std::isfinite(in.goal.heading_tolerance_rad)
          || in.goal.heading_tolerance_rad < 0
          || in.goal.header.frame != in.state.header.frame
          || !fresh(in.goal.header, in.goal.valid_until_ns, now)
          || route.waypoints.empty() || route.waypoints.size() > 10000) {
        return reject(PlanRejectReason::kInvalidInput, in.goal.target.position,
                      0);
      }
      for (std::size_t i = 0; i < route.waypoints.size(); ++i) {
        const auto& waypoint = route.waypoints[i];
        if (!poseValid(waypoint.pose)) {
          return reject(PlanRejectReason::kInvalidInput, waypoint.pose.position,
                        i);
        }
      }
      out.header = in.state.header;
      out.task_id = in.goal.task_id;
      out.terrain_sequence = in.terrain.surface.header.sequence;
      out.terrain_session = in.terrain.surface.header.session;
      out.valid_until_ns = std::min({now + 200000000, in.state.valid_until_ns,
                                     in.terrain.surface.valid_until_ns,
                                     in.goal.valid_until_ns});
      out.status = PlanStatus::kUnsafe;
      VolumeGuard guard(in, max_age, legacy);
      if (!guard.valid()) {
        return rejectWith(guard.diagnostic());
      }
      PlanDiagnostic guard_failure;
      if (!guard.point(in.state.pose.position, &guard_failure)) {
        const auto reason =
            guard_failure.reason == PlanRejectReason::kTerrainGuard
                ? PlanRejectReason::kTerrainGuardStart
            : guard_failure.reason == PlanRejectReason::kDynamicGuard
                ? PlanRejectReason::kDynamicGuard
                : PlanRejectReason::kVolumeGuardStart;
        return rejectWith(guard_failure, reason);
      }
      const auto& start = in.state.pose.position;
      const auto& g = in.terrain.surface;
      const double res = g.resolution_m;
      const auto terrainCell = [&](const Vec3d& p) -> const TerrainCell& {
        return g.at(static_cast<std::size_t>((p.x() - g.origin.x) / res),
                    static_cast<std::size_t>((p.y() - g.origin.y) / res));
      };
      const double heading_error = std::remainder(
          yaw(in.goal.target) - yaw(in.state.pose), 2 * std::acos(-1.));
      const bool spinning = in.motion.mode == ChassisMotionMode::kSpin;
      const bool aligned = std::abs(heading_error)
                        <= in.goal.heading_tolerance_rad;
      const bool at_position = (start - in.goal.target.position).norm()
                            <= in.goal.position_tolerance_m;
      const bool timed = method == LocalTrajectory::kNeuPan
                      || method == LocalTrajectory::kMppi;
      // 全局路线可能来自上一个模式。按当前快照判定到达，避免把零长引导线
      // 交给分段速度求解器。切回普通模式时仍可在当前位置对齐任务航向。
      const bool hold = in.goal.task == NavigationTask::kHold;
      if (hold
          || (at_position
              && (spinning || timed
                  || (route.status == PlanStatus::kArrived && aligned)))) {
        // 原地指令也受动态障碍的最短预测期限约束。
        for (const auto& obstacle : in.terrain.dynamic_obstacles) {
          out.valid_until_ns = std::min(out.valid_until_ns,
                                        obstacle.valid_until_ns);
        }
        PlanDiagnostic dynamic_failure;
        if (!guard.dynamicFree(start, (out.valid_until_ns - now) * 1e-9, 0.,
                               &dynamic_failure)) {
          return rejectWith(dynamic_failure);
        }
        TrajectoryPoint stopped;
        stopped.pose = in.state.pose;
        if (!hold && !spinning && !aligned) {
          stopped.pose.orientation = in.goal.target.orientation;
        }
        stopped.terrain = terrainCell(start).type;
        out.waypoints.push_back(stopped);
        out.status = hold || spinning || aligned ? PlanStatus::kArrived
                                                 : PlanStatus::kReady;
        return out;
      }
      speed = std::min(speed, in.robot.max_speed_mps);
      // Track the nearest forward part of the global route; bound local search
      // and prediction to 2 seconds of travel instead of replanning to the
      // goal.
      // 预测覆盖不足时缩短局部时域并按比例限速，避免因远处失联目标直接停车。
      constexpr double kFullHorizon = 2.;
      constexpr double kMinHorizon = .5;
      const double covered = std::max(kMinHorizon, guard.predictionHorizon());
      const double horizon = std::min(kFullHorizon, covered);
      if (covered < kFullHorizon) {
        speed *= std::max(.25, covered / kFullHorizon);
      }
      std::size_t nearest = 0;
      for (std::size_t i = 1; i < route.waypoints.size(); ++i) {
        if ((route.waypoints[i].pose.position - start).squaredNorm()
            < (route.waypoints[nearest].pose.position - start).squaredNorm()) {
          nearest = i;
        }
      }
      Vec3d target = start;
      double remaining = speed * horizon;
      for (std::size_t i = nearest; i < route.waypoints.size(); ++i) {
        const Vec3d delta = route.waypoints[i].pose.position - target;
        if (delta.norm() >= remaining && delta.norm() > 1e-9) {
          target += delta.normalized() * remaining;
          break;
        }
        target += delta;
        remaining -= delta.norm();
      }
      // A small world-aligned window; heights are sampled from supported
      // terrain.
      const double sample_step = .25
                               * std::min(res, in.terrain.volume->resolution_m);
      const bool minco = method == LocalTrajectory::kMinco;
      const bool use_minco_opt = method == LocalTrajectory::kMincoOpt;
      const int sx = int((start.x() - g.origin.x) / res);
      const int sy = int((start.y() - g.origin.y) / res);
      const int radius = int(std::ceil((speed * horizon + 1.) / res));
      const int ox = std::max(0, sx - radius), oy = std::max(0, sy - radius);
      const int w = std::min(int(g.width), sx + radius + 1) - ox;
      const int h = std::min(int(g.height), sy + radius + 1) - oy;
      const auto world = [&](double x, double y) -> Vec3d {
        const int ix = std::clamp(int(x) + ox, 0, int(g.width) - 1);
        const int iy = std::clamp(int(y) + oy, 0, int(g.height) - 1);
        return {g.origin.x + (x + ox) * res, g.origin.y + (y + oy) * res,
                g.at(ix, iy).ground_z};
      };
      std::vector<unsigned char> costs(std::size_t(w) * h, 254);
      for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
          const auto p = (x + ox == sx && y + oy == sy) ? start
                                                        : world(x + .5, y + .5);
          // 到达时刻按到起点的名义路程估计；最终轨迹仍由 actual time 复核。
          // 这样搜索不会把“当前在附近、但经过时已经离开”的移动目标当成
          // 永久静态障碍。
          const double arrival_s = std::min(
              horizon, (p - start).head<2>().norm() / speed);
          if (guard.point(p) && guard.dynamicFreeAt(p, arrival_s)) {
            costs[y * w + x] = 0;
          }
        }
      }
      jps_planner::JPSState search;
      search.costmap_data = costs.data();
      search.size_x = w;
      search.size_y = h;
      std::vector<std::pair<double, double>> grid_path;
      if (!jps_planner::JPSAlgorithm::generatePath(
              {}, search, sx - ox, sy - oy,
              int((target.x() - g.origin.x) / res) - ox,
              int((target.y() - g.origin.y) / res) - oy, grid_path)) {
        return reject(PlanRejectReason::kJpsFailed, target, 0);
      }
      grid_path = jps_planner::JPSAlgorithm::detourCornerHuggingDiagonals(
          grid_path, costs.data(), w, h, false);
      std::vector<Vec3d> guide{start};
      for (std::size_t i = 1; i + 1 < grid_path.size(); ++i) {
        guide.push_back(world(grid_path[i].first, grid_path[i].second));
      }
      guide.push_back(target);
      const auto safe = [&](const std::vector<Vec3d>& points,
                            bool ground_projected = false,
                            const std::vector<double>* required_times = nullptr,
                            bool trajectory_stage = false,
                            PlanDiagnostic* why = nullptr) {
        const auto mapGuardReason =
            [&](PlanRejectReason detail) -> PlanRejectReason {
          if (!trajectory_stage) {
            return PlanRejectReason::kGuideUnsafe;
          }
          switch (detail) {
            case PlanRejectReason::kTerrainGuard:
              return PlanRejectReason::kTrajectoryTerrain;
            case PlanRejectReason::kDynamicGuard:
              return PlanRejectReason::kTrajectoryDynamic;
            case PlanRejectReason::kVolumeGuardInput:
            case PlanRejectReason::kVolumeGuardBounds:
            case PlanRejectReason::kVolumeGuardOccupied:
            case PlanRejectReason::kVolumeGuardUnknown:
              return PlanRejectReason::kTrajectoryVolume;
            default:
              return PlanRejectReason::kTrajectoryKinematics;
          }
        };
        const auto fail =
            [&](PlanRejectReason detail, const Vec3d& position,
                std::size_t index, std::size_t sample_index,
                PlanRejectReason reason = PlanRejectReason::kNone) {
              if (why) {
                why->reason = reason == PlanRejectReason::kNone
                                ? mapGuardReason(detail)
                                : reason;
                why->detail = detail;
                why->position = position;
                why->index = index;
                why->sample_index = sample_index;
              }
              return false;
            };
        if (points.empty()) {
          return fail(PlanRejectReason::kEmptyTrajectory, Vec3d::Zero(), 0, 0);
        }
        std::vector<double> nominal;
        if (!required_times) {
          nominal.assign(points.size(), 0.);
          for (std::size_t i = 1; i < points.size(); ++i) {
            nominal[i] = nominal[i - 1]
                       + (points[i] - points[i - 1]).norm() / speed;
          }
        }
        const auto& times = required_times ? *required_times : nominal;
        if (times.size() != points.size()) {
          return fail(PlanRejectReason::kTrajectoryKinematics, points.front(),
                      0, 0);
        }
        const bool guide_times = required_times == nullptr;
        const auto dynamicFree = [&](const Vec3d& p, double time_s,
                                     PlanDiagnostic* detail) {
          if (ground_projected) {
            Vec3d ground = p;
            ground.z() = terrainCell(p).ground_z;
            return guard.dynamicFreeAt(ground, time_s, .5 * sample_step,
                                       detail);
          }
          return guard.dynamicFreeAt(p, time_s, 0., detail);
        };
        for (std::size_t i = 0; i < points.size(); ++i) {
          if (times[i] < 0) {
            return fail(
                PlanRejectReason::kTrajectoryKinematics,
                ground_projected ? Vec3d(points[i].x(), points[i].y(),
                                         terrainCell(points[i]).ground_z)
                                 : points[i],
                0, i,
                trajectory_stage ? PlanRejectReason::kTrajectoryKinematics
                                 : PlanRejectReason::kNone);
          }
          PlanDiagnostic point_detail;
          if (!guard.point(points[i], &point_detail)) {
            return fail(point_detail.reason, point_detail.position,
                        point_detail.index, i);
          }
          // 引导路径可能因绕障长于局部时域；超出时域的部分不会在本轮执行，
          // 由最终采样的时间标定重新检查。采样轨迹则必须被预测覆盖。
          PlanDiagnostic dynamic_detail;
          if ((!guide_times || times[i] <= guard.predictionHorizon())
              && !dynamicFree(points[i], times[i], &dynamic_detail)) {
            const Vec3d position = ground_projected
                                     ? Vec3d(points[i].x(), points[i].y(),
                                             terrainCell(points[i]).ground_z)
                                     : points[i];
            return fail(dynamic_detail.reason, position, dynamic_detail.index,
                        i);
          }
          PlanDiagnostic segment_detail;
          if (i && !guard.segment(points[i - 1], points[i], &segment_detail)) {
            return fail(
                segment_detail.reason,
                ground_projected
                    ? Vec3d(segment_detail.position.x(),
                            segment_detail.position.y(),
                            terrainCell(segment_detail.position).ground_z)
                    : segment_detail.position,
                segment_detail.index, i);
          }
          if (i) {
            const double spacing = ground_projected ? sample_step : .25 * res;
            const int n = std::max(
                1,
                int(std::ceil((points[i] - points[i - 1]).norm() / spacing)));
            const double t0 = times[i - 1], t1 = times[i];
            for (int j = 1; j < n; ++j) {
              const double fraction = static_cast<double>(j) / n;
              const double time_s = t0 + (t1 - t0) * fraction;
              const Vec3d sample_p = points[i - 1]
                                   + (points[i] - points[i - 1]) * fraction;
              PlanDiagnostic interpolation_detail;
              if ((!guide_times || time_s <= guard.predictionHorizon())
                  && !dynamicFree(sample_p, time_s, &interpolation_detail)) {
                const Vec3d position = ground_projected
                                         ? Vec3d(sample_p.x(), sample_p.y(),
                                                 terrainCell(sample_p).ground_z)
                                         : sample_p;
                return fail(interpolation_detail.reason, position,
                            interpolation_detail.index, i);
              }
            }
          }
        }
        return true;
      };
      PlanDiagnostic guide_diagnostic;
      if (!safe(guide, false, nullptr, false, &guide_diagnostic)) {
        return rejectWith(guide_diagnostic);
      }
      if (minco || use_minco_opt || timed) {
        std::vector<TrajectoryPoint> samples;
        const auto sampleTimes =
            [](const std::vector<TrajectoryPoint>& points) {
              std::vector<double> times;
              times.reserve(points.size());
              for (const auto& sample : points) {
                times.push_back(sample.time_from_start_s);
              }
              return times;
            };
        const auto samplesSafe = [&](const std::vector<TrajectoryPoint>& points,
                                     PlanDiagnostic* why) {
          std::vector<Vec3d> positions;
          positions.reserve(points.size());
          for (const auto& sample : points) {
            positions.emplace_back(sample.pose.position.x(),
                                   sample.pose.position.y(), 0.);
          }
          const auto times = sampleTimes(points);
          return !points.empty() && safe(positions, true, &times, true, why);
        };
        PlanDiagnostic sample_diagnostic;
        if (use_minco_opt) {
          // 复用局部 JPS 掩码构造距离场；路点位置、分段时间和末端状态由
          // MINCO 联合优化。复核失败时退回固定引导点的原 MINCO。
          auto distance = perception::signedDistance2D(costs, w, h, res, 253);
          MincoDistanceField field;
          field.width = w;
          field.height = h;
          field.resolution_m = res;
          field.origin = {g.origin.x + (ox + .5) * res,
                          g.origin.y + (oy + .5) * res};
          field.distance_m = std::move(distance);
          samples = sampleMincoOptimized(guide, in.state.linear_velocity, speed,
                                         horizon, sample_step, minco_opt,
                                         &field);
          if (samples.empty()) {
            sample_diagnostic.reason = PlanRejectReason::kOptimizerFailed;
            sample_diagnostic.detail = PlanRejectReason::kOptimizerFailed;
            sample_diagnostic.position = start;
          } else if (!samplesSafe(samples, &sample_diagnostic)) {
            samples.clear();
          }
          if (samples.empty()) {
            samples = sampleMinco(guide, in.state.linear_velocity, speed,
                                  horizon, sample_step);
            if (samples.empty()) {
              sample_diagnostic.reason = PlanRejectReason::kOptimizerFailed;
              sample_diagnostic.detail = PlanRejectReason::kOptimizerFailed;
              sample_diagnostic.position = start;
            }
          }
        } else if (minco) {
          samples = sampleMinco(guide, in.state.linear_velocity, speed, horizon,
                                sample_step);
        } else if (method == LocalTrajectory::kMppi) {
          // 复用包含车体膨胀与当前动态障碍的局部 JPS 掩码。格心距离仅用于
          // 采样排序，最终仍独立复核加权后整条轨迹在各自时刻的足迹。
          const auto distance = perception::signedDistance2D(costs, w, h, res,
                                                             253);
          const auto obstacleCost = [&](double x, double y) {
            const double ix = (x - g.origin.x) / res - ox;
            const double iy = (y - g.origin.y) / res - oy;
            if (!(ix >= 0 && ix < w && iy >= 0 && iy < h)
                || costs[int(iy) * w + int(ix)] != 0) {
              return std::numeric_limits<double>::infinity();
            }
            // 双线性插值让同一格内的候选也能区分距障碍边界的远近。
            const double u = std::clamp(ix - .5, 0., w - 1.);
            const double v = std::clamp(iy - .5, 0., h - 1.);
            const int left = int(u), top = int(v);
            const auto row = [&](int j) {
              const double a = distance[j * w + left];
              const double b = distance[j * w + std::min(left + 1, w - 1)];
              return a + (u - left) * (b - a);
            };
            const double d = (1 - (v - top)) * row(top)
                           + (v - top) * row(std::min(top + 1, h - 1));
            const double deficit = std::max(0., 1.5 * res - d);
            return 4. * deficit * deficit;
          };
          samples = sampleMppi(guide, in.state.linear_velocity, speed, mppi,
                               obstacleCost);
        } else if (solver) {
          samples = solver->solve(in, guide, speed);
        }
        std::vector<Vec3d> positions;
        positions.reserve(samples.size());
        for (const auto& sample : samples) {
          positions.emplace_back(sample.pose.position.x(),
                                 sample.pose.position.y(), 0.);
        }
        const auto times = sampleTimes(samples);
        PlanDiagnostic check_diagnostic;
        if (!samples.empty()
            && safe(positions, true, &times, true, &check_diagnostic)) {
          if (timed) {
            // 优化器的位置增量和速度积分可能不同，复核有效期内实际要执行
            // 的分段速度，不能只检查预测点之间的连线。
            std::vector<Vec3d> commanded{positions.front()};
            std::vector<double> command_times{0.};
            const double lease = (out.valid_until_ns - now) * 1e-9;
            for (std::size_t i = 1; i < samples.size(); ++i) {
              const auto& prev = samples[i - 1];
              const double dt = std::min(lease, samples[i].time_from_start_s)
                              - prev.time_from_start_s;
              if (dt <= 0) {
                break;
              }
              commanded.push_back(commanded.back() + prev.linear_velocity * dt);
              command_times.push_back(command_times.back() + dt);
            }
            PlanDiagnostic command_diagnostic;
            if (!safe(commanded, true, &command_times, true,
                      &command_diagnostic)) {
              return rejectWith(command_diagnostic);
            }
            out.translation = TranslationMode::kTimedVelocity;
            out.goal_position = in.goal.target.position;
          }
          // The trajectory describes motion along the ground in XY. Query the
          // current terrain rather than interpolating height across terrain
          // steps.
          for (std::size_t i = 0; i < samples.size(); ++i) {
            auto& waypoint = samples[i];
            const auto& cell = terrainCell(waypoint.pose.position);
            if (i != 0) {
              waypoint.pose.position.z() = cell.ground_z;
            }
            waypoint.pose.orientation = in.goal.target.orientation;
            waypoint.terrain = cell.type;
          }
          out.waypoints = std::move(samples);
          out.status = PlanStatus::kReady;
          return out;
        }
        // 保留真实求解失败，分段速度规划失败时不回退到几何跟踪。
        if (timed) {
          if (!samples.empty()) {
            return rejectWith(check_diagnostic);
          }
          if (sample_diagnostic.reason == PlanRejectReason::kNone) {
            sample_diagnostic.reason = PlanRejectReason::kOptimizerFailed;
            sample_diagnostic.detail = PlanRejectReason::kOptimizerFailed;
            sample_diagnostic.position = start;
          }
          return rejectWith(sample_diagnostic);
        }
        // A minimum-jerk curve can cut a corner. Reuse the collision-checked
        // geometric fallback if the polynomial fails in this terrain snapshot.
      }
      PlanDiagnostic fallback_diagnostic;
      const auto fallbackFree = [&](const std::vector<Vec3d>& path) {
        return safe(path, false, nullptr, true, &fallback_diagnostic);
      };
      const auto points = egoSmoothPath(
          guide, res,
          [&](const Vec3d& p) {
            return guard.point(p) && guard.dynamicFreeNow(p);
          },
          fallbackFree);
      double elapsed = 0;
      for (const auto& p : points) {
        if (!out.waypoints.empty()) {
          const double distance =
              (p - out.waypoints.back().pose.position).norm();
          if (distance < 1e-9) {
            continue;
          }
          elapsed += distance / speed;
        }
        // A detour can exceed the prediction horizon. Truncate instead of
        // authorizing motion beyond the interval checked against moving
        // objects.
        if (elapsed > horizon) {
          break;
        }
        TrajectoryPoint waypoint;
        waypoint.pose = in.goal.target;
        waypoint.pose.position = p;
        waypoint.time_from_start_s = elapsed;
        waypoint.terrain = terrainCell(p).type;
        out.waypoints.push_back(waypoint);
      }
      if (out.waypoints.empty()) {
        if (fallback_diagnostic.reason != PlanRejectReason::kNone) {
          return rejectWith(fallback_diagnostic);
        }
        return reject(PlanRejectReason::kEmptyTrajectory, start, 0);
      }
      out.status = PlanStatus::kReady;
      return out;
    }
  }  // namespace

  Trajectory gridLocalPlan(const PlanningInput& in, const Trajectory& route,
                           Timestamp max_age, double speed,
                           LocalTrajectory method, NeuPanSolver* solver,
                           const MppiConfig& mppi,
                           const MincoOptConfig& minco_opt) {
    // 先运行与既有全局/控制器前向兼容的外接方形检查；仅在保守形状误拒时
    // 回退到与任意航向物理包络一致的圆盘检查，避免改变已能安全通行的路径。
    Trajectory legacy = localPlanImpl(in, route, max_age, speed, method, solver,
                                      mppi, minco_opt, true);
    if (legacy.status == PlanStatus::kReady
        || legacy.status == PlanStatus::kArrived) {
      return legacy;
    }
    const bool geometric_reject =
        legacy.diagnostic.reason == PlanRejectReason::kGuideUnsafe
        || legacy.diagnostic.reason == PlanRejectReason::kJpsFailed
        || legacy.diagnostic.reason == PlanRejectReason::kTrajectoryVolume
        || legacy.diagnostic.reason == PlanRejectReason::kTrajectoryTerrain
        || legacy.diagnostic.reason == PlanRejectReason::kVolumeGuardStart
        || legacy.diagnostic.reason == PlanRejectReason::kTerrainGuardStart;
    if (!geometric_reject) {
      return legacy;
    }
    return localPlanImpl(in, route, max_age, speed, method, solver, mppi,
                         minco_opt, false);
  }
}  // namespace pure::planner::detail
