#pragma once

#include <array>
#include <functional>
#include <memory>
#include <vector>

#include "slam/parameters.hpp"

namespace pure::slam::detail {
  /// @brief SLAM 观测使用的至多五个世界系参考点。
  struct ScanNeighbors {
    static constexpr int kLimit = 5;
    std::array<core::Vec3d, kLimit> points;
    int count{0};
  };

  /// @brief 包装算法各自的增量空间索引，实例归定位线程。
  class ScanIndex {
  public:
    virtual ~ScanIndex() = default;
    /// @brief 融合同一批配准后的地图系点，单位 m。
    virtual void add(const std::vector<core::Vec3f>& points) = 0;
    /// @brief 查询距离限制内的参考点。
    virtual ScanNeighbors nearest(const core::Vec3d& point, double radius) = 0;
    /// @brief 拟合平面所需的最小近邻数。
    virtual int minimumNeighbors() const noexcept = 0;
    /// @brief 是否允许同一输出地图体素的后续观测更新内部代表点。
    virtual bool refinesPoints() const noexcept = 0;
  };

  using ScanIndexCreator =
      std::function<std::unique_ptr<ScanIndex>(const Config&)>;
}  // namespace pure::slam::detail
