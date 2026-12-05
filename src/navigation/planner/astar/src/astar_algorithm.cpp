#include "astar_planner/astar_algorithm.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace astar_planner {
  bool generatePath(const std::vector<unsigned char>& costs, int width,
                    int height, int sx, int sy, int gx, int gy,
                    std::vector<std::pair<double, double>>& path) {
    path.clear();
    if (width <= 0 || height <= 0
        || static_cast<std::size_t>(width)
               > std::numeric_limits<std::size_t>::max()
                     / static_cast<std::size_t>(height)
        || costs.size() != static_cast<std::size_t>(width) * height) {
      return false;
    }
    const auto index = [width](int x, int y) {
      return static_cast<std::size_t>(y) * width + x;
    };
    const auto free = [&](int x, int y) {
      return x >= 0 && y >= 0 && x < width && y < height
          && costs[index(x, y)] < 253;
    };
    if (!free(sx, sy) || !free(gx, gy)) {
      return false;
    }
    const double diagonal = std::sqrt(2.0);
    // Octile distance is consistent for unit orthogonal / sqrt(2) diagonal
    // edges, so the first goal popped from the queue has optimal grid length.
    const auto heuristic = [&](int x, int y) {
      const int dx = std::abs(x - gx), dy = std::abs(y - gy);
      return std::max(dx, dy) + (diagonal - 1) * std::min(dx, dy);
    };
    struct Entry {
      double f, g;
      std::size_t id;
      bool operator<(const Entry& other) const {
        if (f != other.f) {
          return f > other.f;
        }
        if (g != other.g) {
          return g < other.g;
        }
        return id > other.id;
      }
    };
    const auto start = index(sx, sy), goal = index(gx, gy);
    std::vector<double> distance(costs.size(),
                                 std::numeric_limits<double>::infinity());
    std::vector<std::size_t> parent(costs.size(), costs.size());
    std::priority_queue<Entry> open;
    distance[start] = 0;
    open.push({heuristic(sx, sy), 0, start});

    while (!open.empty()) {
      const auto current = open.top();
      open.pop();
      // Improved nodes leave stale queue entries behind; never expand those.
      if (current.g != distance[current.id]) {
        continue;
      }
      if (current.id == goal) {
        for (auto id = goal;; id = parent[id]) {
          path.emplace_back(id % width + .5, id / width + .5);
          if (id == start) {
            break;
          }
        }
        std::reverse(path.begin(), path.end());
        return true;
      }
      const int x = static_cast<int>(current.id % width);
      const int y = static_cast<int>(current.id / width);
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          if ((dx == 0 && dy == 0) || !free(x + dx, y + dy)) {
            continue;
          }
          // Both side cells are required, preventing corner cutting before
          // the downstream continuous footprint and spline checks.
          if (dx != 0 && dy != 0 && (!free(x + dx, y) || !free(x, y + dy))) {
            continue;
          }
          const auto next = index(x + dx, y + dy);
          const double candidate = current.g + (dx && dy ? diagonal : 1.0);
          if (candidate < distance[next]) {
            distance[next] = candidate;
            parent[next] = current.id;
            open.push({candidate + heuristic(x + dx, y + dy), candidate, next});
          }
        }
      }
    }
    return false;
  }
}  // namespace astar_planner
