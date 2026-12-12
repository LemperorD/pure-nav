#include "grid_ego.hpp"

#include <algorithm>
#include <climits>

#include "jps_planner/jps_algorithm.hpp"
#include "terrain_guard.hpp"

namespace pure::planner::detail {
  namespace {
    using namespace core;
    using namespace navigation::detail;

    // Lower envelope of parabolas: exact squared Euclidean transform in O(n).
    std::vector<double> edt(const std::vector<double>& f) {
      const int n = static_cast<int>(f.size());
      std::vector<int> v(n);
      std::vector<double> z(n + 1), d(n);
      int k = 0;
      z[0] = -1e30;
      z[1] = 1e30;
      for (int q = 1; q < n; ++q) {
        double s;
        do {
          const int p = v[k];
          s = ((f[q] + double(q) * q) - (f[p] + double(p) * p))
            / (2.0 * (q - p));
          if (s > z[k]) {
            break;
          }
          --k;
        } while (k >= 0);
        ++k;
        v[k] = q;
        z[k] = s;
        z[k + 1] = 1e30;
      }
      k = 0;
      for (int q = 0; q < n; ++q) {
        while (z[k + 1] < q) {
          ++k;
        }
        d[q] = double(q - v[k]) * (q - v[k]) + f[v[k]];
      }
      return d;
    }

    class VolumeGuard {
    public:
      VolumeGuard(const PlanningInput& in, Timestamp age)
          : in_(in),
            terrain_(in.terrain.surface, in.robot, in.state.header.stamp_ns,
                     age) {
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
        for (const auto& o : in.terrain.dynamic_obstacles) {
          valid_ = valid_ && o.position.allFinite() && o.velocity.allFinite()
                && std::isfinite(o.radius_m) && o.radius_m > 0
                && o.header.frame == in.state.header.frame
                && o.header.session == in.state.header.session
                && fresh(o.header, o.valid_until_ns, in.state.header.stamp_ns);
        }
      }
      bool valid() const {
        return valid_;
      }
      bool point(const Vec3d& p) const {
        if (!valid_ || !terrain_.point(p.x(), p.y())) {
          return false;
        }
        const auto& v = *in_.terrain.volume;
        const auto& r = in_.robot;
        const auto& g = in_.terrain.surface;
        const auto x = static_cast<std::size_t>((p.x() - g.origin.x)
                                                / g.resolution_m);
        const auto y = static_cast<std::size_t>((p.y() - g.origin.y)
                                                / g.resolution_m);
        const double ground = g.at(x, y).ground_z;
        // Circumscribed square supports arbitrary chassis yaw. Extra quarter
        // voxel covers the gap between consecutive swept-volume samples.
        const double radius = .5 * std::hypot(r.length_m, r.width_m)
                            + r.safety_margin_m + .25 * v.resolution_m;
        const Vec3d low(p.x() - radius, p.y() - radius, ground + .01);
        const Vec3d high(p.x() + radius, p.y() + radius,
                         ground + r.height_m + r.safety_margin_m);
        const Vec3d a = (low - v.origin) / v.resolution_m;
        const Vec3d b = (high - v.origin) / v.resolution_m;
        if ((a.array() < 0).any() || b.x() >= v.width || b.y() >= v.height
            || b.z() >= v.depth) {
          return false;
        }
        for (int z = int(a.z()); z <= int(b.z()); ++z) {
          for (int y = int(a.y()); y <= int(b.y()); ++y) {
            for (int x = int(a.x()); x <= int(b.x()); ++x) {
              if (v.cells[(std::size_t(z) * v.height + y) * v.width + x]
                  != Occupancy::kFree) {
                return false;
              }
            }
          }
        }
        return true;
      }
      bool segment(const Vec3d& a, const Vec3d& b) const {
        const double resolution = std::min(in_.terrain.surface.resolution_m,
                                           in_.terrain.volume->resolution_m);
        const int count = std::max(
            1, int(std::ceil((b - a).norm() / (.25 * resolution))));
        for (int i = 0; i <= count; ++i) {
          if (!point(a + (b - a) * (double(i) / count))) {
            return false;
          }
        }
        return terrain_.segment(a, b);
      }
      // Reserve the whole constant-velocity obstacle sweep over the local
      // horizon. Conservative in time: prevents crossing even before retiming.
      bool dynamicFree(const Vec3d& p, double horizon) const {
        const auto& r = in_.robot;
        Vec3d center = p;
        center.z() += .5 * r.height_m;
        const double body = .5
                              * std::sqrt(r.length_m * r.length_m
                                          + r.width_m * r.width_m
                                          + r.height_m * r.height_m)
                          + r.safety_margin_m;
        for (const auto& o : in_.terrain.dynamic_obstacles) {
          const double age = (in_.state.header.stamp_ns - o.header.stamp_ns)
                           * 1e-9;
          if ((o.valid_until_ns - in_.state.header.stamp_ns) * 1e-9 < horizon) {
            return false;
          }
          const Vec3d a = o.position + age * o.velocity;
          const Vec3d delta = horizon * o.velocity;
          const double u = delta.squaredNorm() > 1e-12
                             ? std::clamp((center - a).dot(delta)
                                              / delta.squaredNorm(),
                                          0., 1.)
                             : 0.;
          if ((center - a - u * delta).norm() <= body + o.radius_m) {
            return false;
          }
        }
        return true;
      }

    private:
      const PlanningInput& in_;
      TerrainGuard terrain_;
      bool valid_{false};
    };

    // Uniform cubic B-spline with tripled endpoints, evaluated as geometry.
    std::vector<Vec3d> sample(const std::vector<Vec3d>& control) {
      std::vector<Vec3d> c{control.front(), control.front()};
      c.insert(c.end(), control.begin(), control.end());
      c.push_back(control.back());
      c.push_back(control.back());
      std::vector<Vec3d> out;
      for (std::size_t i = 0; i + 3 < c.size(); ++i) {
        for (int j = 0; j < 8; ++j) {
          const double u = j / 8., u2 = u * u, u3 = u2 * u;
          out.push_back(((1 - 3 * u + 3 * u2 - u3) * c[i]
                         + (4 - 6 * u2 + 3 * u3) * c[i + 1]
                         + (1 + 3 * u + 3 * u2 - 3 * u3) * c[i + 2]
                         + u3 * c[i + 3])
                        / 6.);
        }
      }
      out.push_back(control.back());
      return out;
    }
  }  // namespace

  std::vector<float> signedDistance2D(const std::vector<unsigned char>& costs,
                                      int w, int h, double resolution) {
    if (w <= 0 || h <= 0 || costs.size() != std::size_t(w) * h) {
      throw std::invalid_argument("invalid distance field dimensions");
    }
    const auto transform = [&](bool occupied) {
      std::vector<double> data(costs.size()), line;
      for (int y = 0; y < h; ++y) {
        line.resize(w);
        for (int x = 0; x < w; ++x) {
          line[x] = ((costs[y * w + x] >= 253) == occupied) ? 0. : 1e12;
        }
        const auto row = edt(line);
        std::copy(row.begin(), row.end(), data.begin() + y * w);
      }
      for (int x = 0; x < w; ++x) {
        line.resize(h);
        for (int y = 0; y < h; ++y) {
          line[y] = data[y * w + x];
        }
        const auto col = edt(line);
        for (int y = 0; y < h; ++y) {
          data[y * w + x] = col[y];
        }
      }
      return data;
    };
    const auto occupied = transform(true), free = transform(false);
    std::vector<float> result(costs.size());
    for (std::size_t i = 0; i < costs.size(); ++i) {
      result[i] = (costs[i] >= 253 ? -std::sqrt(free[i])
                                   : std::sqrt(occupied[i]))
                * resolution;
    }
    return result;
  }

  Trajectory egoLocalPlan(const PlanningInput& in, const Trajectory& route,
                          Timestamp max_age, double speed) {
    Trajectory out;
    const auto now = in.state.header.stamp_ns;
    if (!snapshotValid(in.state, in.terrain, in.robot, now)) {
      return out;
    }
    if (!poseValid(in.goal.target)
        || in.goal.header.frame != in.state.header.frame
        || !fresh(in.goal.header, in.goal.valid_until_ns, now)
        || route.waypoints.empty() || route.waypoints.size() > 10000) {
      return out;
    }
    for (const auto& waypoint : route.waypoints) {
      if (!poseValid(waypoint.pose)) {
        return out;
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
    VolumeGuard guard(in, max_age);
    if (!guard.valid() || !guard.point(in.state.pose.position)) {
      return out;
    }
    speed = std::min(speed, in.robot.max_speed_mps);
    // Track the nearest forward part of the global route; bound local search
    // and prediction to 2 seconds of travel instead of replanning to the goal.
    constexpr double horizon = 2.;
    const auto start = in.state.pose.position;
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
    const auto& g = in.terrain.surface;
    // A small world-aligned window; heights are sampled from supported terrain.
    const double res = g.resolution_m;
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
        if (guard.point(p) && guard.dynamicFree(p, horizon)) {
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
      return out;
    }
    grid_path = jps_planner::JPSAlgorithm::detourCornerHuggingDiagonals(
        grid_path, costs.data(), w, h, false);
    std::vector<Vec3d> guide{start};
    for (std::size_t i = 1; i + 1 < grid_path.size(); ++i) {
      guide.push_back(world(grid_path[i].first, grid_path[i].second));
    }
    guide.push_back(target);
    const auto safe = [&](const std::vector<Vec3d>& points) {
      for (std::size_t i = 0; i < points.size(); ++i) {
        if (!guard.dynamicFree(points[i], horizon) || !guard.point(points[i])) {
          return false;
        }
        if (i && !guard.segment(points[i - 1], points[i])) {
          return false;
        }
        if (i) {
          const int n = std::max(
              1,
              int(std::ceil((points[i] - points[i - 1]).norm() / (res * .25))));
          for (int j = 1; j < n; ++j) {
            if (!guard.dynamicFree(
                    points[i - 1]
                        + (points[i] - points[i - 1]) * (double(j) / n),
                    horizon)) {
              return false;
            }
          }
        }
      }
      return true;
    };
    if (!safe(guide)) {
      return out;
    }
    // EGO-style rebound: collision control points receive directional support
    // planes obtained by ray marching toward the collision-free guide. Reuse
    // these constraints during smoothness descent; no distance grid is built.
    auto control = guide;
    std::vector<Vec3d> bases(control.size(), Vec3d::Zero());
    std::vector<Vec3d> directions(control.size(), Vec3d::Zero());
    for (int iteration = 0; iteration < 30 && control.size() > 2; ++iteration) {
      auto next = control;
      for (std::size_t i = 1; i + 1 < control.size(); ++i) {
        Vec3d gradient = 2. * control[i] - control[i - 1] - control[i + 1];
        gradient += .2 * (control[i] - guide[i]);
        if (!guard.point(control[i])
            || !guard.dynamicFree(control[i], horizon)) {
          const Vec3d delta = guide[i] - control[i];
          if (delta.norm() > 1e-9) {
            const Vec3d direction = delta.normalized();
            Vec3d base = guide[i];
            for (double a = 0; a <= 1.; a += .05) {
              const Vec3d probe = control[i] + a * delta;
              if (guard.point(probe) && guard.dynamicFree(probe, horizon)) {
                base = probe;
                break;
              }
            }
            bases[i] = base;
            directions[i] = direction;
          }
        }
        if (directions[i].squaredNorm() > .5) {
          const double violation = .5 * res
                                 - (control[i] - bases[i]).dot(directions[i]);
          gradient -= 8. * std::max(0., violation) * directions[i];
        }
        next[i] -= .1 * gradient;
      }
      control = std::move(next);
    }
    auto points = sample(control);
    if (!safe(points)) {
      points = sample(guide);
    }
    if (!safe(points)) {
      points = guide;
    }
    double elapsed = 0;
    for (const auto& p : points) {
      if (!out.waypoints.empty()) {
        const double distance = (p - out.waypoints.back().pose.position).norm();
        if (distance < 1e-9) {
          continue;
        }
        elapsed += distance / speed;
      }
      // A detour can exceed the prediction horizon. Truncate instead of
      // authorizing motion beyond the interval checked against moving objects.
      if (elapsed > horizon) {
        break;
      }
      TrajectoryPoint waypoint;
      waypoint.pose = in.goal.target;
      waypoint.pose.position = p;
      waypoint.time_from_start_s = elapsed;
      const int x = int((p.x() - g.origin.x) / res);
      const int y = int((p.y() - g.origin.y) / res);
      waypoint.terrain = g.at(x, y).type;
      out.waypoints.push_back(waypoint);
    }
    if (out.waypoints.empty()) {
      return out;
    }
    out.status = route.status == PlanStatus::kArrived ? PlanStatus::kArrived
                                                      : PlanStatus::kReady;
    return out;
  }
}  // namespace pure::planner::detail
