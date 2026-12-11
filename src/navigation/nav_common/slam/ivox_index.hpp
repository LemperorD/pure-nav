#pragma once

#include "slam/scan_index.hpp"

namespace pure::slam::detail {
  /// @brief 为 Faster-LIO 和 Point-LIO 的不同 iVox 实现适配相同查询接口。
  template <typename IVox, int MinimumNeighbors>
  class IVoxIndex final : public ScanIndex {
  public:
    explicit IVoxIndex(const Config& config)
        : map_(typename IVox::Options{
              static_cast<float>(config.index_resolution_m), 0,
              IVox::NearbyType::NEARBY26, config.max_map_points + 1}) {
    }

    void add(const std::vector<core::Vec3f>& points) override {
      typename IVox::PointVector cloud;
      cloud.reserve(points.size());
      for (const auto& p : points) {
        cloud.emplace_back(p.x(), p.y(), p.z());
      }
      map_.AddPoints(cloud);
    }

    ScanNeighbors nearest(const core::Vec3d& point, double radius) override {
      ScanNeighbors result;
      candidates_.clear();
      map_.GetClosestPoint(pcl::PointXYZ(point.x(), point.y(), point.z()),
                           candidates_, ScanNeighbors::kLimit, radius);
      for (const auto& p : candidates_) {
        result.points[result.count++] =
            p.getVector3fMap().template cast<double>();
      }
      return result;
    }

    int minimumNeighbors() const noexcept override {
      return MinimumNeighbors;
    }

    bool refinesPoints() const noexcept override {
      return false;
    }

  private:
    IVox map_;
    typename IVox::PointVector candidates_;
  };
}  // namespace pure::slam::detail
