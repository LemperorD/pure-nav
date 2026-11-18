#pragma once
#include <cstddef>
#include <memory>
#include <vector>

namespace pure_nav {
// Compatibility representation used by the imported terrain kernels. This is an
// in-process value container, not a serialized message or a core SLAM scan.
struct PointXYZI {
  float x{0}, y{0}, z{0}, intensity{0};
};
struct PointCloud {
  using Ptr = std::shared_ptr<PointCloud>;
  using ConstPtr = std::shared_ptr<const PointCloud>;
  std::vector<PointXYZI> points;
  std::size_t size() const noexcept { return points.size(); }
  bool empty() const noexcept { return points.empty(); }
  void clear() noexcept { points.clear(); }
  void reserve(std::size_t count) { points.reserve(count); }
  void push_back(const PointXYZI& point) { points.push_back(point); }
  PointXYZI& operator[](std::size_t index) { return points[index]; }
  const PointXYZI& operator[](std::size_t index) const { return points[index]; }
  PointXYZI& back() { return points.back(); }
  const PointXYZI& back() const { return points.back(); }
  auto begin() noexcept { return points.begin(); }
  auto end() noexcept { return points.end(); }
  auto begin() const noexcept { return points.begin(); }
  auto end() const noexcept { return points.end(); }
  PointCloud& operator+=(const PointCloud& other) {
    if (this == &other) {
      const auto copy = points;
      points.insert(points.end(), copy.begin(), copy.end());
    } else {
      points.insert(points.end(), other.points.begin(), other.points.end());
    }
    return *this;
  }
};
} // namespace pure_nav
