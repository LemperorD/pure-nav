#include <cmath>
#include <iostream>
#include <limits>
#include <queue>
#include <random>
#include <stdexcept>

#include "astar_planner/astar_algorithm.hpp"

#define CHECK(expr)                                     \
  do {                                                  \
    if (!(expr))                                        \
      throw std::runtime_error("check failed: " #expr); \
  } while (false)

using Path = std::vector<std::pair<double, double>>;

// Independent Dijkstra oracle: compare optimal length, not a particular tie
// break or implementation-specific sequence of equally optimal cells.
double shortest(const std::vector<unsigned char>& map, int w, int h) {
  std::vector<double> d(map.size(), std::numeric_limits<double>::infinity());
  using Item = std::pair<double, int>;
  std::priority_queue<Item, std::vector<Item>, std::greater<Item>> queue;
  d[0] = 0;
  queue.emplace(0, 0);
  auto free = [&](int x, int y) {
    return x >= 0 && x < w && y >= 0 && y < h && map[y * w + x] < 253;
  };
  while (!queue.empty()) {
    const auto [cost, id] = queue.top();
    queue.pop();
    if (cost != d[id]) {
      continue;
    }
    int x = id % w, y = id / w;
    for (int ny = y - 1; ny <= y + 1; ++ny) {
      for (int nx = x - 1; nx <= x + 1; ++nx) {
        if ((nx == x && ny == y) || !free(nx, ny)) {
          continue;
        }
        if (nx != x && ny != y && (!free(nx, y) || !free(x, ny))) {
          continue;
        }
        const int next = ny * w + nx;
        const double candidate = cost + std::hypot(nx - x, ny - y);
        if (candidate < d[next]) {
          d[next] = candidate;
          queue.emplace(candidate, next);
        }
      }
    }
  }
  return d.back();
}

int main() {
  try {
    Path path{
        {99, 99}
    };
    CHECK(!astar_planner::generatePath({}, 0, 1, 0, 0, 0, 0, path));
    CHECK(path.empty());
    CHECK(!astar_planner::generatePath({0}, 2, 2, 0, 0, 1, 1, path));
    CHECK(!astar_planner::generatePath({0}, 1, 1, -1, 0, 0, 0, path));
    CHECK(!astar_planner::generatePath({0}, 1, 1, 0, 0, 1, 0, path));
    for (unsigned char blocked : {253, 254, 255}) {
      CHECK(!astar_planner::generatePath({blocked}, 1, 1, 0, 0, 0, 0, path));
    }
    CHECK(astar_planner::generatePath({0}, 1, 1, 0, 0, 0, 0, path));
    CHECK(path
          == Path({
              {.5, .5}
    }));
    CHECK(astar_planner::generatePath({0, 254, 0, 0}, 2, 2, 0, 0, 1, 1, path));
    CHECK(path.size() == 3);
    CHECK(
        !astar_planner::generatePath({0, 254, 254, 0}, 2, 2, 0, 0, 1, 1, path));
    CHECK(path.empty());
    CHECK(astar_planner::generatePath(std::vector<unsigned char>(30, 0), 30, 1,
                                      0, 0, 29, 0, path));
    CHECK(path.size() == 30);  // No collinear pruning before B-spline fitting.
    CHECK(astar_planner::generatePath(std::vector<unsigned char>(30, 0), 1, 30,
                                      0, 29, 0, 0, path));
    CHECK(path.size() == 30 && path.front().second == 29.5);

    std::mt19937 rng(2026);
    for (int trial = 0; trial < 200; ++trial) {
      constexpr int w = 12, h = 9;
      std::vector<unsigned char> map(w * h, 0);
      for (auto& cell : map) {
        cell = rng() % 4 == 0 ? 254 : 0;
      }
      map.front() = map.back() = 0;
      const double expected = shortest(map, w, h);
      const bool found = astar_planner::generatePath(map, w, h, 0, 0, w - 1,
                                                     h - 1, path);
      CHECK(found == std::isfinite(expected));
      if (!found) {
        CHECK(path.empty());
        continue;
      }
      CHECK(path.front() == std::make_pair(.5, .5));
      CHECK(path.back() == std::make_pair(w - .5, h - .5));
      double length = 0;
      for (std::size_t i = 1; i < path.size(); ++i) {
        const int x = static_cast<int>(path[i - 1].first);
        const int y = static_cast<int>(path[i - 1].second);
        const int nx = static_cast<int>(path[i].first);
        const int ny = static_cast<int>(path[i].second);
        CHECK(std::abs(x - nx) <= 1 && std::abs(y - ny) <= 1);
        CHECK(x != nx || y != ny);
        CHECK(map[ny * w + nx] < 253);
        if (x != nx && y != ny) {
          CHECK(map[y * w + nx] < 253 && map[ny * w + x] < 253);
        }
        length += std::hypot(nx - x, ny - y);
      }
      CHECK(std::abs(length - expected) < 1e-9);
    }
    std::cout << "A* grid contracts passed\n";
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
