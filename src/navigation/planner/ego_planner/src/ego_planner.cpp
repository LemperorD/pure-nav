#include "ego_planner/ego_planner.hpp"

#include <algorithm>
#include <utility>

namespace pure::planner::detail {
  namespace {
    using core::Vec3d;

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

  std::vector<core::Vec3d> egoSmoothPath(
      const std::vector<core::Vec3d>& guide, double resolution,
      const std::function<bool(const core::Vec3d&)>& point_free,
      const std::function<bool(const std::vector<core::Vec3d>&)>& path_free) {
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
        if (!point_free(control[i])) {
          const Vec3d delta = guide[i] - control[i];
          if (delta.norm() > 1e-9) {
            const Vec3d direction = delta.normalized();
            Vec3d base = guide[i];
            for (double a = 0; a <= 1.; a += .05) {
              const Vec3d probe = control[i] + a * delta;
              if (point_free(probe)) {
                base = probe;
                break;
              }
            }
            bases[i] = base;
            directions[i] = direction;
          }
        }
        if (directions[i].squaredNorm() > .5) {
          const double violation = .5 * resolution
                                 - (control[i] - bases[i]).dot(directions[i]);
          gradient -= 8. * std::max(0., violation) * directions[i];
        }
        next[i] -= .1 * gradient;
      }
      control = std::move(next);
    }
    auto points = sample(control);
    if (!path_free(points)) {
      points = sample(guide);
    }
    if (!path_free(points)) {
      points = guide;
    }
    return points;
  }
}  // namespace pure::planner::detail
