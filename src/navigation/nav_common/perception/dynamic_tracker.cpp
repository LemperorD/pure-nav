#include "dynamic_tracker.hpp"

#include <deque>
#include <map>
#include <set>

namespace pure::perception {
  std::vector<core::DynamicObstacle> DynamicTracker::update(
      const core::TerrainInput& input) {
    using namespace core;
    const auto& header = input.state.header;
    const double dt = (header.stamp_ns - previous_header_.stamp_ns) * 1e-9;
    const bool continuous = header.session == previous_header_.session
                         && header.frame == previous_header_.frame && dt > 0
                         && dt <= .5;
    if (!continuous) {
      previous_.clear();
      moving_.clear();
    }
    using Key = std::pair<int, int>;
    std::map<Key, std::vector<Vec3d>> bins;
    if (!input.registered_scan.complete
        || input.registered_scan.header.frame != header.frame) {
      return moving_;
    }
    constexpr double resolution = .25;
    for (const auto& point : input.registered_scan.points) {
      const Vec3d p = point.position.cast<double>();
      const Vec3d relative = p - input.state.pose.position;
      // This default detector is deliberately limited to the current ground
      // layer. Terrain/volume guards continue to handle static geometry.
      if (!p.allFinite() || relative.z() < .12 || relative.z() > 2.
          || relative.head<2>().norm() > 12.
          || relative.head<2>().norm()
                 < .5 * std::hypot(input.robot.length_m, input.robot.width_m)
                       + input.robot.safety_margin_m) {
        continue;
      }
      bins[{int(std::floor(p.x() / resolution)),
            int(std::floor(p.y() / resolution))}]
          .push_back(p);
    }
    std::vector<DynamicObstacle> clusters;
    while (!bins.empty()) {
      std::deque<Key> queue{bins.begin()->first};
      std::vector<Vec3d> points;
      while (!queue.empty()) {
        const auto key = queue.front();
        queue.pop_front();
        const auto found = bins.find(key);
        if (found == bins.end()) {
          continue;
        }
        points.insert(points.end(), found->second.begin(), found->second.end());
        bins.erase(found);
        for (int y = -1; y <= 1; ++y) {
          for (int x = -1; x <= 1; ++x) {
            const Key neighbor{key.first + x, key.second + y};
            if (bins.count(neighbor)) {
              queue.push_back(neighbor);
            }
          }
        }
      }
      if (points.size() < 3) {
        continue;
      }
      DynamicObstacle object;
      object.header = header;
      for (const auto& p : points) {
        object.position += p;
      }
      object.position /= double(points.size());
      for (const auto& p : points) {
        object.radius_m = std::max(object.radius_m,
                                   (p - object.position).norm());
      }
      if (object.radius_m > 1.5) {
        continue;
      }
      object.radius_m += .25;
      object.valid_until_ns = header.stamp_ns + 2500000000LL;
      clusters.push_back(object);
    }
    std::set<std::size_t> used;
    std::vector<DynamicObstacle> moving;
    for (auto& object : clusters) {
      std::size_t best = previous_.size();
      double distance = .8;
      for (std::size_t i = 0; i < previous_.size(); ++i) {
        if (used.count(i)) {
          continue;
        }
        const double d = (object.position - previous_[i].position).norm();
        if (d < distance) {
          distance = d;
          best = i;
        }
      }
      if (best < previous_.size()) {
        used.insert(best);
        object.velocity = (object.position - previous_[best].position) / dt;
        const double speed = object.velocity.norm();
        if (speed >= .15 && speed <= 5.) {
          moving.push_back(object);
        }
      }
    }
    // Brief loss of a previously moving return is not proof of free space.
    // Keep its original prediction lease; the planner stops when it expires.
    for (const auto& old : moving_) {
      bool matched = false;
      const Vec3d predicted =
          old.position
          + old.velocity * ((header.stamp_ns - old.header.stamp_ns) * 1e-9);
      for (const auto& object : clusters) {
        if ((object.position - predicted).norm() < .8) {
          matched = true;
          break;
        }
      }
      if (!matched && header.stamp_ns < old.valid_until_ns) {
        moving.push_back(old);
      }
    }
    previous_ = std::move(clusters);
    previous_header_ = header;
    moving_ = moving;
    return moving;
  }
}  // namespace pure::perception
