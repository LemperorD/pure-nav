#include "voxel_index.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <unordered_map>
#include <vector>

namespace pure::slam::pointlio_new {
  namespace {
    using Cell = std::array<int, 3>;

    struct CellHash {
      std::size_t operator()(const Cell& cell) const noexcept {
        // 用不同质数混合各轴，负坐标先转无符号以避免有符号溢出。
        return static_cast<std::size_t>(cell[0]) * 73856093u
             ^ static_cast<std::size_t>(cell[1]) * 19349663u
             ^ static_cast<std::size_t>(cell[2]) * 83492791u;
      }
    };

    // 点面拟合只需要五个点，维护有序小数组可避免每次查询分配内存。
    struct NearestPoints {
      detail::ScanNeighbors result;
      std::array<double, detail::ScanNeighbors::kLimit> distances{};

      void insert(const core::Vec3d& point, double squared_distance) {
        const auto end = distances.begin() + result.count;
        const auto slot = std::upper_bound(distances.begin(), end,
                                           squared_distance);
        if (slot == distances.end()) {
          return;
        }
        const int index = static_cast<int>(slot - distances.begin());
        if (result.count < detail::ScanNeighbors::kLimit) {
          ++result.count;
        }
        for (int i = result.count - 1; i > index; --i) {
          distances[i] = distances[i - 1];
          result.points[i] = result.points[i - 1];
        }
        distances[index] = squared_distance;
        result.points[index] = point;
      }
    };

    class VoxelIndex final : public detail::ScanIndex {
    public:
      explicit VoxelIndex(double resolution) : resolution_(resolution) {
      }

      void add(const std::vector<core::Vec3f>& points) override {
        for (const auto& point : points) {
          cells_[cellOf(point.cast<double>())].push_back(point);
        }
      }

      detail::ScanNeighbors nearest(const core::Vec3d& point,
                                    double radius) override {
        const Cell center = cellOf(point);
        NearestPoints nearest;
        const double radius_squared = radius * radius;
        for (int x = center[0] - 1; x <= center[0] + 1; ++x) {
          for (int y = center[1] - 1; y <= center[1] + 1; ++y) {
            for (int z = center[2] - 1; z <= center[2] + 1; ++z) {
              const auto cell = cells_.find({x, y, z});
              if (cell == cells_.end()) {
                continue;
              }
              for (const auto& candidate : cell->second) {
                const core::Vec3d position = candidate.cast<double>();
                const double distance = (position - point).squaredNorm();
                if (distance < radius_squared) {
                  nearest.insert(position, distance);
                }
              }
            }
          }
        }
        return nearest.result;
      }

      int minimumNeighbors() const noexcept override {
        return detail::ScanNeighbors::kLimit;
      }

      bool refinesPoints() const noexcept override {
        return false;
      }

    private:
      Cell cellOf(const core::Vec3d& point) const {
        // 公共层限制坐标绝对值不超过 10⁶ m，分辨率至少 0.01 m。
        // 向下取整保证原点两侧的体素边界采用同一种半开区间。
        const auto cell =
            (point / resolution_).array().floor().cast<int>().eval();
        return {cell.x(), cell.y(), cell.z()};
      }

      double resolution_;
      std::unordered_map<Cell, std::vector<core::Vec3f>, CellHash> cells_;
    };
  }  // namespace

  std::unique_ptr<detail::ScanIndex> makeVoxelIndex(const Config& config) {
    return std::make_unique<VoxelIndex>(config.index_resolution_m);
  }
}  // namespace pure::slam::pointlio_new
