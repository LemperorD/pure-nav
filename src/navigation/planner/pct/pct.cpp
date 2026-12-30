#include "planner/pct/pct.hpp"

#include <optional>
#include <queue>

#include "terrain_guard.hpp"

namespace pure::planner::detail {
  namespace {
    using namespace core;
    constexpr double kEpsilon = 1e-6;
    constexpr auto kNone = std::numeric_limits<std::size_t>::max();

    struct Layer {
      int x, y;
      double floor, ceiling, cost;
      double distance = std::numeric_limits<double>::infinity();
      std::size_t parent = kNone;
      std::optional<bool> passable{};
    };

    bool volumeValid(const GridMap2D& g, const GridMap3D& v, Timestamp now,
                     Timestamp age) {
      return v.width && v.height && v.depth && v.width <= SIZE_MAX / v.height
          && v.depth <= SIZE_MAX / (v.width * v.height)
          && v.cells.size() == v.depth * v.width * v.height
          && v.header.frame == g.header.frame
          && v.header.session == g.header.session && v.header.stamp_ns <= now
          && v.header.stamp_ns >= now - age && v.origin.allFinite()
          && std::isfinite(v.resolution_m) && v.resolution_m > 0;
    }

    // 滚动体素图与地表不一定对齐。计算半开区间覆盖的所有体素，
    // 只消除坐标换算在整数边界的舍入误差，越界区域视为未知。
    struct Range {
      std::size_t begin = 0, end = 0;
    };

    Range covered(double origin, double step, int cell, double base,
                  double voxel, std::size_t count) {
      constexpr double kIndexTolerance = 1e-9;
      const double low = std::floor(((origin - base) + cell * step) / voxel
                                    + kIndexTolerance);
      const double high = std::ceil(
          ((origin - base) + (cell + 1.) * step) / voxel - kIndexTolerance);
      if (!(low >= 0 && low < high && high <= count)) {
        return {};
      }
      return {static_cast<std::size_t>(low), static_cast<std::size_t>(high)};
    }

    Occupancy slice(const GridMap3D& v, Range xs, Range ys, std::size_t z) {
      const auto offset = z * v.width * v.height;
      const auto first = v.cells[offset + ys.begin * v.width + xs.begin];
      for (auto y = ys.begin; y < ys.end; ++y) {
        for (auto x = xs.begin; x < xs.end; ++x) {
          // 混合区域既不能作为完整支撑面，也不能计入净空。
          if (v.cells[offset + y * v.width + x] != first) {
            return Occupancy::kUnknown;
          }
        }
      }
      return first;
    }

    class Tomogram {
    public:
      Tomogram(const PlanningInput& in, Timestamp age)
          : grid(in.terrain.surface),
            robot(in.robot),
            resolution(grid.resolution_m),
            radius(.5 * std::hypot(robot.length_m, robot.width_m)
                   + robot.safety_margin_m),
            height(robot.height_m + robot.safety_margin_m) {
        navigation::detail::TerrainGuard guard(grid, robot,
                                               in.state.header.stamp_ns, age);
        const auto& v = *in.terrain.volume;
        const auto plane = grid.cells.size();
        offsets.reserve(plane + 1);
        layers.reserve(plane);
        // 同一列的每段连续空闲体素对应一个地面/顶棚对。未知体素
        // 截断净空，也不能作为上一层的支撑。用列偏移避免稠密三维搜索。
        for (std::size_t i = 0; i < plane; ++i) {
          offsets.push_back(layers.size());
          const int x = i % grid.width;
          const int y = i / grid.width;
          if (!guard.cell(x, y)) {
            continue;
          }
          const auto& cell = grid.cells[i];
          const auto xs = covered(grid.origin.x, resolution, x, v.origin.x(),
                                  v.resolution_m, v.width);
          const auto ys = covered(grid.origin.y, resolution, y, v.origin.y(),
                                  v.resolution_m, v.height);
          if (!xs.end || !ys.end) {
            continue;
          }
          auto at = [&](std::size_t z) { return slice(v, xs, ys, z); };
          for (std::size_t z = 0; z < v.depth;) {
            if (at(z) != Occupancy::kFree) {
              ++z;
              continue;
            }
            const auto first = z;
            while (z < v.depth && at(z) == Occupancy::kFree) {
              ++z;
            }
            if (!first || at(first - 1) != Occupancy::kOccupied) {
              continue;
            }
            double floor = v.origin.z() + first * v.resolution_m;
            double ceiling = v.origin.z() + z * v.resolution_m;
            // 真值体素化允许地面落在首个空闲体素内部。保留亚栅格高程。
            if (cell.ground_z >= floor - kEpsilon
                && cell.ground_z < floor + v.resolution_m - kEpsilon) {
              floor = cell.ground_z;
              ceiling = std::min(ceiling, floor + cell.clearance_m);
            }
            if (ceiling - floor + kEpsilon >= height) {
              // 余量小于一个车高时线性增加代价，优先通过宽松层。
              const double penalty = std::clamp(
                  1 - (ceiling - floor - height) / height, 0., 1.);
              layers.push_back(
                  {x, y, floor, ceiling, cell.traversal_cost + penalty});
            }
          }
        }
        offsets.push_back(layers.size());
      }

      std::size_t anchor(const Vec3d& p) const {
        const double x = (p.x() - grid.origin.x) / resolution;
        const double y = (p.y() - grid.origin.y) / resolution;
        if (!(x >= 0 && x < grid.width && y >= 0 && y < grid.height)) {
          return kNone;
        }
        const auto col = index(static_cast<int>(x), static_cast<int>(y));
        for (auto i = offsets[col]; i < offsets[col + 1]; ++i) {
          const auto& layer = layers[i];
          // 足底估计和射线地面会有偏差，按可上台阶/下落差限制吸附距离。
          if (p.z() >= layer.floor - robot.max_step_up_m - kEpsilon
              && p.z() < layer.ceiling
              && p.z() - layer.floor <= robot.max_drop_down_m + kEpsilon
              && footprint(p.x(), p.y(), layer)) {
            return i;
          }
        }
        return kNone;
      }

      bool search(std::size_t start, std::size_t goal,
                  std::vector<Vec3d>& points) {
        using Entry = std::pair<double, std::size_t>;
        std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>>
            open;
        const auto heuristic = [&](const Layer& a) {
          return distance(a, layers[goal]);
        };
        layers[start].distance = 0;
        open.emplace(heuristic(layers[start]), start);
        while (!open.empty()) {
          const auto [score, id] = open.top();
          open.pop();
          const auto& a = layers[id];
          if (score > a.distance + heuristic(a)) {
            continue;
          }
          if (id == goal) {
            for (auto i = id; i != kNone; i = layers[i].parent) {
              points.push_back(center(layers[i]));
            }
            std::reverse(points.begin(), points.end());
            return true;
          }
          // 相邻列间可跨层，禁止在同一列直接升降或从障碍角穿过。
          for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
              if ((!dx && !dy) || !inside(a.x + dx, a.y + dy)) {
                continue;
              }
              const auto col = index(a.x + dx, a.y + dy);
              for (auto j = offsets[col]; j < offsets[col + 1]; ++j) {
                auto& b = layers[j];
                const double length = distance(a, b);
                const double next = a.distance
                                  + length * (1 + .5 * (a.cost + b.cost));
                if (next >= b.distance || !connected(a, b) || !clear(b)) {
                  continue;
                }
                if (dx && dy
                    && (!via(a.x + dx, a.y, a, b)
                        || !via(a.x, a.y + dy, a, b))) {
                  continue;
                }
                b.distance = next;
                b.parent = id;
                open.emplace(next + heuristic(b), j);
              }
            }
          }
        }
        return false;
      }

    private:
      bool inside(int x, int y) const {
        return x >= 0 && y >= 0 && x < static_cast<int>(grid.width)
            && y < static_cast<int>(grid.height);
      }
      std::size_t index(int x, int y) const {
        return y * grid.width + x;
      }
      Vec3d center(const Layer& a) const {
        return {grid.origin.x + (a.x + .5) * resolution,
                grid.origin.y + (a.y + .5) * resolution, a.floor};
      }
      double distance(const Layer& a, const Layer& b) const {
        return (center(a) - center(b)).norm();
      }
      bool connected(const Layer& a, const Layer& b) const {
        const double dz = b.floor - a.floor;
        const double step = dz > 0 ? robot.max_step_up_m
                                   : robot.max_drop_down_m;
        const double slope = std::min(
            robot.max_cross_slope_rad,
            dz > 0 ? robot.max_uphill_rad : robot.max_downhill_rad);
        const double run = resolution * std::hypot(b.x - a.x, b.y - a.y);
        return (std::abs(dz) <= step + kEpsilon
                || std::atan2(std::abs(dz), run) <= slope)
            && std::min(a.ceiling, b.ceiling) - std::max(a.floor, b.floor)
                       + kEpsilon
                   >= height;
      }
      bool footprint(double x, double y, const Layer& a) const {
        const double left = (x - radius - grid.origin.x) / resolution;
        const double right = (x + radius - grid.origin.x) / resolution;
        const double bottom = (y - radius - grid.origin.y) / resolution;
        const double top = (y + radius - grid.origin.y) / resolution;
        if (!(left >= 0 && bottom >= 0 && right < grid.width
              && top < grid.height)) {
          return false;
        }
        for (int row = static_cast<int>(bottom); row <= top; ++row) {
          for (int col = static_cast<int>(left); col <= right; ++col) {
            const auto i = index(col, row);
            bool support = false;
            for (auto j = offsets[i]; j < offsets[i + 1]; ++j) {
              if (connected(a, layers[j])) {
                support = true;
                break;
              }
            }
            if (!support) {
              return false;
            }
          }
        }
        return true;
      }
      bool clear(Layer& a) {
        if (!a.passable) {
          const auto p = center(a);
          a.passable = footprint(p.x(), p.y(), a);
        }
        return *a.passable;
      }
      bool via(int x, int y, const Layer& a, const Layer& b) {
        const auto col = index(x, y);
        for (auto i = offsets[col]; i < offsets[col + 1]; ++i) {
          auto& middle = layers[i];
          if (connected(a, middle) && connected(middle, b) && clear(middle)) {
            return true;
          }
        }
        return false;
      }
      const GridMap2D& grid;
      const RobotCapability& robot;
      const double resolution, radius, height;
      std::vector<std::size_t> offsets;
      std::vector<Layer> layers;
    };
  }  // namespace

  PlanStatus pctPath(const PlanningInput& in, Timestamp age,
                     std::vector<Vec3d>& points) {
    points.clear();
    const auto& v = in.terrain.volume;
    if (!v
        || !volumeValid(in.terrain.surface, *v, in.state.header.stamp_ns,
                        age)) {
      return PlanStatus::kUnsafe;
    }
    Tomogram graph(in, age);
    const auto& start = in.state.pose.position;
    const auto& goal = in.goal.target.position;
    const auto from = graph.anchor(start);
    const auto to = graph.anchor(goal);
    if (from == kNone || to == kNone) {
      return PlanStatus::kUnsafe;
    }
    if (!graph.search(from, to, points)) {
      return PlanStatus::kUnreachable;
    }
    points.front() = start;
    if (points.size() == 1) {
      points.push_back(goal);
    }
    points.back() = goal;
    return PlanStatus::kReady;
  }

  bool onCurrentSurface(const PlanningInput& in, const Trajectory& route) {
    const auto& g = in.terrain.surface;
    if (!g.valid()) {
      return false;
    }
    for (std::size_t i = 0; i < route.waypoints.size(); ++i) {
      const auto& p = route.waypoints[i].pose.position;
      const double x = (p.x() - g.origin.x) / g.resolution_m;
      const double y = (p.y() - g.origin.y) / g.resolution_m;
      if (!(x >= 0 && y >= 0 && x < g.width && y < g.height)) {
        return false;
      }
      const double dz = p.z() - g.at(x, y).ground_z;
      if (!(dz >= -in.robot.max_step_up_m - kEpsilon
            && dz <= in.robot.max_drop_down_m + kEpsilon)) {
        return false;
      }
    }
    return true;
  }
}  // namespace pure::planner::detail
