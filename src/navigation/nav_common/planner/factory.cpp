#include <algorithm>
#include <array>
#include <optional>
#include <string_view>

#include "astar_planner/astar_algorithm.hpp"
#include "bspline_optimizer/bspline_optimizer.hpp"
#include "config/yaml.hpp"
#include "grid_esdf/grid_esdf.hpp"
#include "grid_local/grid_local.hpp"
#include "jps_planner/jps_algorithm.hpp"
#include "nav_common/planner.hpp"
#include "planner/pct/pct.hpp"
#include "recovery.hpp"
#include "terrain_guard.hpp"

namespace pure::planner {
  namespace {
    using namespace core;
    using namespace navigation::detail;
    constexpr unsigned char kBlockedCost = 253;
    struct Config {
      double frequency, speed;
      Timestamp validity, cell_age;
      int samples;
      bool smooth;
      bool astar;
      bool pct;
      std::optional<detail::LocalTrajectory> grid_local;
      detail::MppiConfig mppi;
      detail::MincoOptConfig minco_opt;
    };
    bool supported(std::string_view algorithm) {
      constexpr std::array<std::string_view, 10> algorithms{
          "pct",
          "jps",
          "jps_bspline",
          "astar",
          "astar_bspline",
          "grid_esdf_ego",
          "grid_esdf_minco",
          "grid_esdf_minco_opt",
          "grid_esdf_neupan",
          "grid_esdf_mppi"};
      return std::find(algorithms.begin(), algorithms.end(), algorithm)
          != algorithms.end();
    }
    class Planner final : public IPlan {
    public:
      explicit Planner(Config config) : c_(config) {
      }
      void init() override {
        if (c_.grid_local == detail::LocalTrajectory::kNeuPan) {
          solver_ = std::make_unique<detail::NeuPanSolver>();
        }
        initialized_ = true;
      }
      double getFreq() const noexcept override {
        return c_.frequency;
      }
      Trajectory globalPlan(const PlanningInput& in) override {
        if (c_.pct) {
          return plan(in, false, true);
        }
        // 先保留历史外接方形策略；仅当方角误拒导致全局规划失败时，
        // 回退到与任意航向一致的外接圆盘策略，避免已有可行路线被改变。
        Trajectory legacy = plan(in, c_.grid_local.has_value(), true, false);
        if (legacy.status == PlanStatus::kReady
            || legacy.status == PlanStatus::kArrived) {
          return legacy;
        }
        Trajectory exact = plan(in, c_.grid_local.has_value(), true, true);
        if (exact.status == PlanStatus::kReady
            || exact.status == PlanStatus::kArrived) {
          return exact;
        }
        return legacy;
      }
      Trajectory localPlan(const PlanningInput& in,
                           const Trajectory& route) override {
        requireInit();
        Trajectory out;
        const auto now = in.state.header.stamp_ns;
        if ((route.status != PlanStatus::kReady
             && route.status != PlanStatus::kArrived)
            || route.task_id != in.goal.task_id
            || route.header.frame != in.goal.header.frame
            || route.terrain_session != in.terrain.surface.header.session
            || !fresh(route.header, route.valid_until_ns, now)
            || (c_.pct && !detail::onCurrentSurface(in, route))
            || route.waypoints.empty()) {
          out.diagnostic.reason = PlanRejectReason::kInvalidRoute;
          out.diagnostic.detail = PlanRejectReason::kInvalidRoute;
          out.diagnostic.position = in.state.pose.position;
          return out;
        }
        if (c_.grid_local) {
          return detail::gridLocalPlan(in, route, c_.cell_age, c_.speed,
                                       *c_.grid_local, solver_.get(), c_.mppi,
                                       c_.minco_opt);
        }
        // Replan against the latest surface; never smooth an obsolete collision
        // map.
        return plan(in, c_.smooth, false);
      }

    private:
      void requireInit() const {
        if (!initialized_) {
          throw std::logic_error("planner must be initialized");
        }
      }
      Trajectory plan(const PlanningInput& in, bool smooth, bool global,
                      bool circular = false) {
        requireInit();
        Trajectory out;
        const auto now = in.state.header.stamp_ns;
        if (!in.motion.valid()
            || !snapshotValid(in.state, in.terrain, in.robot, now)
            || !poseValid(in.goal.target)
            || in.goal.header.frame != in.state.header.frame
            || !fresh(in.goal.header, in.goal.valid_until_ns, now)
            || !std::isfinite(in.goal.position_tolerance_m)
            || in.goal.position_tolerance_m < 0
            || !std::isfinite(in.goal.heading_tolerance_rad)
            || in.goal.heading_tolerance_rad < 0) {
          return out;
        }
        out.header = in.state.header;
        out.task_id = in.goal.task_id;
        const auto& g = in.terrain.surface;
        out.terrain_sequence = g.header.sequence;
        out.terrain_session = g.header.session;
        // A global route is cached geometry, never a command authorization.
        // Local planning rechecks current state/terrain and issues a shorter
        // control lease.
        out.valid_until_ns =
            global ? std::min(in.goal.valid_until_ns, now + c_.validity)
                   : std::min({in.state.valid_until_ns, g.valid_until_ns,
                               in.goal.valid_until_ns, now + c_.validity});
        out.status = PlanStatus::kUnsafe;
        // Patrol sequencing and multi-level passage traversal belong to a
        // backend with explicit support for those tasks. Do not silently treat
        // them as GoTo.
        if (in.goal.task != NavigationTask::kGoTo
            && in.goal.task != NavigationTask::kReturnToSupply
            && in.goal.task != NavigationTask::kHold) {
          return out;
        }
        TerrainGuard guard(g, in.robot, now, c_.cell_age, circular);
        const auto& start = in.state.pose.position;
        const auto goal = in.goal.task == NavigationTask::kHold
                            ? start
                            : in.goal.target.position;
        if (!c_.pct && !guard.point(start.x(), start.y())
            && in.goal.task != NavigationTask::kHold) {
          if (const auto exit = recoveryExit(g, in.robot, now, c_.cell_age,
                                             start)) {
            out.recovering = true;
            out.status = PlanStatus::kReady;
            TrajectoryPoint first, last;
            first.pose = in.state.pose;
            last.pose = first.pose;
            last.pose.position = *exit;
            last.time_from_start_s = (*exit - start).norm()
                                   / std::min(kRecoverySpeedMps,
                                              in.robot.max_speed_mps);
            out.waypoints = {first, last};
          }
          return out;
        }
        if ((!c_.pct || in.goal.task == NavigationTask::kHold)
            && !guard.point(goal.x(), goal.y())) {
          return out;
        }
        if (in.goal.task == NavigationTask::kHold) {
          TrajectoryPoint point;
          point.pose = in.state.pose;
          point.terrain = g.at(static_cast<std::size_t>((start.x() - g.origin.x)
                                                        / g.resolution_m),
                               static_cast<std::size_t>((start.y() - g.origin.y)
                                                        / g.resolution_m))
                              .type;
          out.waypoints.push_back(point);
          out.status = PlanStatus::kArrived;
          return out;
        }
        const double speed = std::min(c_.speed, in.robot.max_speed_mps);
        const auto gridX = [&](double x) {
          return static_cast<int>((x - g.origin.x) / g.resolution_m);
        };
        const auto gridY = [&](double y) {
          return static_cast<int>((y - g.origin.y) / g.resolution_m);
        };
        if (c_.pct) {
          std::vector<Vec3d> points;
          out.status = detail::pctPath(in, c_.cell_age, points);
          if (out.status == PlanStatus::kReady) {
            fillRoute(in, points, speed, out);
          }
          return out;
        }
        const std::size_t start_col = gridX(start.x());
        const std::size_t start_row = gridY(start.y());
        std::vector<unsigned char> costs(g.cells.size(), 254);
        for (std::size_t y = 0; y < g.height; ++y) {
          for (std::size_t x = 0; x < g.width; ++x) {
            const bool at_start = x == start_col && y == start_row;
            if (guard.point(at_start ? start.x()
                                     : g.origin.x + (x + .5) * g.resolution_m,
                            at_start
                                ? start.y()
                                : g.origin.y + (y + .5) * g.resolution_m)) {
              costs[y * g.width + x] = static_cast<unsigned char>(
                  std::min(static_cast<double>(kBlockedCost - 1),
                           g.cells[y * g.width + x].traversal_cost));
            }
          }
        }
        const int width = static_cast<int>(g.width);
        const int height = static_cast<int>(g.height);
        std::vector<std::pair<double, double>> path;
        bool found = false;
        if (c_.astar) {
          found = astar_planner::generatePath(
              costs, width, height, gridX(start.x()), gridY(start.y()),
              gridX(goal.x()), gridY(goal.y()), path);
        } else {
          jps_planner::JPSState state;
          state.costmap_data = costs.data();
          state.size_x = width;
          state.size_y = height;
          found = jps_planner::JPSAlgorithm::generatePath(
              {}, state, gridX(start.x()), gridY(start.y()), gridX(goal.x()),
              gridY(goal.y()), path);
          // JPS allows a diagonal with one blocked side; replace it with an
          // orthogonal detour before continuous checks. A* already forbids
          // it.
          if (found) {
            path = jps_planner::JPSAlgorithm::detourCornerHuggingDiagonals(
                path, costs.data(), width, height, false);
          }
        }
        if (!found) {
          out.status = PlanStatus::kUnreachable;
          return out;
        }
        auto convert = [&](const auto& points) {
          std::vector<Vec3d> result{start};
          // Start/goal cell centers are search anchors, not motion targets.
          // Keeping the first center makes frequent replans pull an
          // off-center robot back to its own cell indefinitely. Connect the
          // exact poses to interior nodes.
          for (std::size_t i = 1; i + 1 < points.size(); ++i) {
            const auto& p = points[i];
            const double x = g.origin.x + p.first * g.resolution_m,
                         y = g.origin.y + p.second * g.resolution_m;
            if (!guard.point(x, y)) {
              return std::vector<Vec3d>{};
            }
            result.emplace_back(x, y, g.at(gridX(x), gridY(y)).ground_z);
          }
          result.push_back(goal);
          for (std::size_t i = 1; i < result.size(); ++i) {
            if (!guard.segment(result[i - 1], result[i])) {
              return std::vector<Vec3d>{};
            }
          }
          return result;
        };
        auto points = convert(path);
        if (points.empty()) {
          return out;
        }
        if (smooth && path.size() >= 8) {
          bspline_optimizer::BSplineOptimizer optimizer;
          auto anchored = path;
          anchored.front() = {(start.x() - g.origin.x) / g.resolution_m,
                              (start.y() - g.origin.y) / g.resolution_m};
          anchored.back() = {(goal.x() - g.origin.x) / g.resolution_m,
                             (goal.y() - g.origin.y) / g.resolution_m};
          if (optimizer.fit(anchored)) {
            // fit() resets optimizer state; install the map after fitting.
            optimizer.state().costmap_data = costs.data();
            optimizer.state().costmap_w = width;
            optimizer.state().costmap_h = height;
            std::vector<float> distance;
            if (global && c_.grid_local) {
              distance = perception::signedDistance2D(
                  costs, width, height, g.resolution_m, kBlockedCost);
              optimizer.state().esdf_distance = distance.data();
              optimizer.state().esdf_w = width;
              optimizer.state().esdf_h = height;
              optimizer.state().esdf_resolution = g.resolution_m;
              optimizer.state().esdf_origin_x = g.origin.x;
              optimizer.state().esdf_origin_y = g.origin.y;
            }
            auto candidate = convert(
                optimizer.optimize(c_.samples).smoothed_path);
            if (!candidate.empty()) {
              points = std::move(candidate);
            }
          }
        }
        fillRoute(in, points, speed, out);
        return out;
      }
      void fillRoute(const PlanningInput& in, const std::vector<Vec3d>& points,
                     double speed, Trajectory& out) const {
        const auto& g = in.terrain.surface;
        const auto& start = in.state.pose.position;
        const auto& goal = in.goal.target.position;
        double elapsed = 0;
        for (std::size_t i = 0; i < points.size(); ++i) {
          if (i && (points[i] - points[i - 1]).norm() < 1e-9) {
            continue;
          }
          TrajectoryPoint p;
          p.pose.position = points[i];
          p.pose.orientation = in.goal.task == NavigationTask::kHold
                                 ? in.state.pose.orientation
                                 : in.goal.target.orientation;
          if (!out.waypoints.empty()) {
            elapsed += (points[i] - out.waypoints.back().pose.position).norm()
                     / speed;
          }
          p.time_from_start_s = elapsed;
          p.terrain = g.at((points[i].x() - g.origin.x) / g.resolution_m,
                           (points[i].y() - g.origin.y) / g.resolution_m)
                          .type;
          out.waypoints.push_back(p);
        }
        const double angle = std::remainder(
            yaw(in.goal.target) - yaw(in.state.pose), 2 * std::acos(-1.0));
        // 自转没有固定终点航向，不能等车头偶然转到目标角才报告到达。
        const bool heading_ready = in.motion.mode == ChassisMotionMode::kSpin
                                || std::abs(angle)
                                       <= in.goal.heading_tolerance_rad;
        out.status = (goal - start).norm() <= in.goal.position_tolerance_m
                          && heading_ready
                       ? PlanStatus::kArrived
                       : PlanStatus::kReady;
      }
      Config c_;
      std::unique_ptr<detail::NeuPanSolver> solver_;
      bool initialized_{false};
    };
  }  // namespace
  std::filesystem::path defaultConfigPath(const std::string& algorithm) {
    if (!supported(algorithm)) {
      throw std::invalid_argument("unknown planner algorithm: " + algorithm);
    }
    return common::config::moduleFile(
        std::filesystem::path(PURE_NAV_PLANNER_ROOT) / algorithm);
  }
  std::unique_ptr<core::INavigationFactory> makeFactoryFor(
      const std::string& algorithm) {
    const auto path = defaultConfigPath(algorithm);
    const auto root = common::config::load(path);
    if (common::config::value<std::string>(root, "algorithm") != algorithm) {
      throw std::invalid_argument(
          "planner config belongs to another algorithm: " + path.string());
    }
    return makeFactory(path);
  }
  std::unique_ptr<core::INavigationFactory> makeFactory(
      const std::filesystem::path& path) {
    using namespace common::config;
    try {
      const auto root = common::config::load(path);
      const auto algorithm = value<std::string>(root, "algorithm");
      detail::MppiConfig mppi{};
      detail::MincoOptConfig minco_opt{};
      if (algorithm == "grid_esdf_mppi") {
        keys(root,
             {"version", "algorithm", "frequency_hz", "validity_s",
              "max_cell_age_s", "cruise_speed_mps", "smoothing_samples",
              "mppi_samples", "mppi_iterations", "mppi_temperature",
              "mppi_noise_std_mps"},
             "planner");
        mppi = {value<int>(root, "mppi_samples"),
                value<int>(root, "mppi_iterations"),
                number(root, "mppi_temperature"),
                number(root, "mppi_noise_std_mps")};
        if (mppi.samples < 2 || mppi.samples > 4096 || mppi.iterations < 1
            || mppi.iterations > 10) {
          throw std::invalid_argument(
              "MPPI sample or iteration count out of range");
        }
      } else if (algorithm == "grid_esdf_minco_opt") {
        keys(root,
             {"version", "algorithm", "frequency_hz", "validity_s",
              "max_cell_age_s", "cruise_speed_mps", "smoothing_samples",
              "max_acceleration_mps2", "safe_distance_m", "shape_iterations",
              "refine_iterations", "integral_samples", "time_resolution_s",
              "max_waypoints", "obstacle_weight", "feasibility_weight",
              "time_weight"},
             "planner");
        minco_opt.max_acceleration_mps2 = number(root, "max_acceleration_mps2");
        minco_opt.safe_distance_m = number(root, "safe_distance_m", true);
        minco_opt.shape_iterations = value<int>(root, "shape_iterations");
        minco_opt.refine_iterations = value<int>(root, "refine_iterations");
        minco_opt.integral_samples = value<int>(root, "integral_samples");
        minco_opt.time_resolution_s = number(root, "time_resolution_s");
        minco_opt.max_waypoints = value<int>(root, "max_waypoints");
        minco_opt.obstacle_weight = number(root, "obstacle_weight", true);
        minco_opt.feasibility_weight = number(root, "feasibility_weight", true);
        minco_opt.time_weight = number(root, "time_weight", true);
        if (minco_opt.max_acceleration_mps2 < .1
            || minco_opt.max_acceleration_mps2 > 20
            || minco_opt.safe_distance_m > 5 || minco_opt.shape_iterations < 1
            || minco_opt.shape_iterations > 20000
            || minco_opt.refine_iterations < 1
            || minco_opt.refine_iterations > 20000
            || minco_opt.integral_samples < 1 || minco_opt.integral_samples > 64
            || minco_opt.time_resolution_s < .05
            || minco_opt.time_resolution_s > 2 || minco_opt.max_waypoints < 3
            || minco_opt.max_waypoints > 50 || minco_opt.obstacle_weight > 1e6
            || minco_opt.feasibility_weight > 1e6
            || minco_opt.time_weight > 1e6) {
          throw std::invalid_argument("MINCO optimizer parameter out of range");
        }
      } else {
        keys(root,
             {"version", "algorithm", "frequency_hz", "validity_s",
              "max_cell_age_s", "cruise_speed_mps", "smoothing_samples"},
             "planner");
      }
      if (value<int>(root, "version") != 1 || !supported(algorithm)) {
        throw std::invalid_argument("unsupported planner version or algorithm");
      }
      const double validity = number(root, "validity_s"),
                   age = number(root, "max_cell_age_s");
      const int samples = value<int>(root, "smoothing_samples");
      if (validity < 1e-9 || validity > 60 || age < 1e-9 || age > 3600
          || samples < 2 || samples > 10000) {
        throw std::invalid_argument(
            "planner duration or sample count out of range");
      }
      std::optional<detail::LocalTrajectory> grid_local;
      if (algorithm == "grid_esdf_ego" || algorithm == "pct") {
        grid_local = detail::LocalTrajectory::kEgo;
      } else if (algorithm == "grid_esdf_minco") {
        grid_local = detail::LocalTrajectory::kMinco;
      } else if (algorithm == "grid_esdf_minco_opt") {
        grid_local = detail::LocalTrajectory::kMincoOpt;
      } else if (algorithm == "grid_esdf_neupan") {
        grid_local = detail::LocalTrajectory::kNeuPan;
      } else if (algorithm == "grid_esdf_mppi") {
        grid_local = detail::LocalTrajectory::kMppi;
      }
      const Config config{
          number(root, "frequency_hz"),
          number(root, "cruise_speed_mps"),
          static_cast<Timestamp>(validity * 1e9),
          static_cast<Timestamp>(age * 1e9),
          samples,
          algorithm == "jps_bspline" || algorithm == "astar_bspline",
          algorithm == "astar" || algorithm == "astar_bspline",
          algorithm == "pct",
          grid_local,
          mppi,
          minco_opt};
      return std::make_unique<NavigationFactory<Planner>>(
          [config] { return std::make_unique<Planner>(config); });
    } catch (const YAML::Exception& e) {
      throw std::invalid_argument(path.string() + ": " + e.what());
    }
  }
}  // namespace pure::planner
