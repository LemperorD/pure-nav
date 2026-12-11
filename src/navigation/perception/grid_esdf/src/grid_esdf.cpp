#include "grid_esdf/grid_esdf.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace pure::perception {
  namespace {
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
  }  // namespace

  std::vector<float> signedDistance2D(const std::vector<unsigned char>& costs,
                                      int w, int h, double resolution,
                                      unsigned char blocked_at) {
    if (w <= 0 || h <= 0 || costs.size() != std::size_t(w) * h) {
      throw std::invalid_argument("invalid distance field dimensions");
    }
    const auto transform = [&](bool occupied) {
      std::vector<double> data(costs.size()), line;
      for (int y = 0; y < h; ++y) {
        line.resize(w);
        for (int x = 0; x < w; ++x) {
          const bool blocked = costs[y * w + x] >= blocked_at;
          line[x] = blocked == occupied ? 0. : 1e12;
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
      result[i] = (costs[i] >= blocked_at ? -std::sqrt(free[i])
                                          : std::sqrt(occupied[i]))
                * resolution;
    }
    return result;
  }
}  // namespace pure::perception
