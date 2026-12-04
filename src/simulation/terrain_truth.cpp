#include "terrain_truth.hpp"
#ifdef PURE_NAV_HAS_GAZEBO_SIM
#include <deque>

namespace pure::simulation {
  core::GridMap2D sampleTerrainTruth(SceneRay& ray,
                                     const core::DataHeader& header,
                                     double ground) {
    using namespace core;
    GridMap2D g;
    g.header = header;
    g.resolution_m = .2;
    g.valid_until_ns = header.stamp_ns + 500000000;
    const auto low = ray.minimum(), high = ray.maximum();
    g.origin = {std::floor(low.X() / .2) * .2, std::floor(low.Y() / .2) * .2};
    g.width = static_cast<std::size_t>(std::ceil((high.X() - g.origin.x) / .2));
    g.height = static_cast<std::size_t>(
        std::ceil((high.Y() - g.origin.y) / .2));
    if (!g.width || !g.height || g.width > 1024 || g.height > 1024) {
      throw std::runtime_error("static scene exceeds terrain sampling bounds");
    }
    g.cells.resize(g.width * g.height);
    std::vector<bool> connected(g.cells.size(), false);
    std::deque<std::size_t> queue;
    for (std::size_t y = 0; y < g.height; ++y) {
      for (std::size_t x = 0; x < g.width; ++x) {
        auto& c = g.cells[y * g.width + x];
        const double wx = g.origin.x + (x + .5) * .2,
                     wy = g.origin.y + (y + .5) * .2;
        double distance;
        std::string entity;
        gz::math::Vector3d normal;
        ray.SetPoints({wx, wy, high.Z() + 1}, {wx, wy, low.Z() - 1});
        ray.GetIntersection(distance, entity, &normal);
        if (entity.empty()) {
          continue;
        }
        double z = high.Z() + 1 - distance;
        double clearance = std::numeric_limits<double>::infinity();
        bool passage = false;
        // Look below a roof only when a separate floor and ceiling are both
        // measured. Do not infer a hole from an absent lidar return.
        if (z > ground + .8) {
          ray.SetPoints({wx, wy, ground + .25}, {wx, wy, low.Z() - 1});
          gz::math::Vector3d floor_normal;
          ray.GetIntersection(distance, entity, &floor_normal);
          const double floor = ground + .25 - distance;
          if (!entity.empty() && std::abs(floor - ground) <= .08
              && floor_normal.Z() > .9) {
            ray.SetPoints({wx, wy, floor + .01}, {wx, wy, high.Z() + 1});
            ray.GetIntersection(distance, entity);
            if (!entity.empty() && distance > .3) {
              z = floor;
              clearance = distance + .01;
              normal = floor_normal;
              passage = true;
            }
          }
        }
        c.observed_ns = header.stamp_ns;
        c.ground_z = z;
        c.normal = {normal.X(), normal.Y(), normal.Z()};
        c.slope_rad = std::acos(std::clamp(normal.Z(), -1., 1.));
        c.roughness_m = 0;
        c.step_up_m = 0;
        c.drop_down_m = 0;
        c.clearance_m = clearance;
        c.confidence = 1;
        c.traversal_cost = 0;
        c.support = GroundSupport::kSupported;
        c.type = passage ? TerrainType::kPassage : TerrainType::kObstacle;
        c.traversal = passage ? Traversability::kRestricted
                              : Traversability::kBlocked;
        if (!passage && std::abs(z - ground) <= .08 && c.slope_rad <= .6) {
          connected[y * g.width + x] = true;
          queue.push_back(y * g.width + x);
        }
      }
    }
    // Grow only across continuous support. An elevated wall top stays an
    // obstacle; a real ramp connects its plateau to the current support layer.
    while (!queue.empty()) {
      const auto id = queue.front();
      queue.pop_front();
      auto& c = g.cells[id];
      c.type = c.slope_rad > .03 ? TerrainType::kSlope : TerrainType::kFlat;
      c.traversal = c.slope_rad <= .15 ? Traversability::kTraversable
                                       : Traversability::kBlocked;
      for (const auto& offset : std::vector<std::pair<int, int>>{
               { 1,  0},
               {-1,  0},
               { 0,  1},
               { 0, -1}
      }) {
        const int x = static_cast<int>(id % g.width) + offset.first,
                  y = static_cast<int>(id / g.width) + offset.second;
        if (x < 0 || y < 0 || x >= static_cast<int>(g.width)
            || y >= static_cast<int>(g.height)) {
          continue;
        }
        const auto next = static_cast<std::size_t>(y) * g.width + x;
        const auto& neighbor = g.cells[next];
        if (connected[next] || neighbor.type == TerrainType::kPassage
            || neighbor.support != GroundSupport::kSupported
            || neighbor.slope_rad > .6
            || std::abs(neighbor.ground_z - c.ground_z) > .14) {
          continue;
        }
        connected[next] = true;
        queue.push_back(next);
      }
    }
    return g;
  }
}  // namespace pure::simulation
#endif
