#pragma once
#include <cstddef>
#include <memory>
#include <vector>

namespace pure_nav {
  /// @brief 原地形算法使用的进程内点类型，不作为跨进程协议。
  struct PointXYZI {
    float x{0};          ///< X 坐标，m。
    float y{0};          ///< Y 坐标，m。
    float z{0};          ///< Z 坐标，m。
    float intensity{0};  ///< 反射强度。
  };
  /// @brief 原地形算法的点云容器，与核心定位扫描类型独立。
  struct PointCloud {
    using Ptr = std::shared_ptr<PointCloud>;
    using ConstPtr = std::shared_ptr<const PointCloud>;
    std::vector<PointXYZI> points;  ///< 当前点数组。

    /// @brief 点的个数。
    std::size_t size() const noexcept {
      return points.size();
    }

    /// @brief 检查容器是否为空。
    bool empty() const noexcept {
      return points.empty();
    }

    /// @brief 清空点数组，保留分配的容量。
    void clear() noexcept {
      points.clear();
    }

    /// @brief 为至少 count 个点预留容量。
    void reserve(std::size_t count) {
      points.reserve(count);
    }

    /// @brief 追加一个点。
    void push_back(const PointXYZI& point) {
      points.push_back(point);
    }

    /// @brief 按索引访问可修改的点，不检查越界。
    PointXYZI& operator[](std::size_t index) {
      return points[index];
    }

    /// @brief 按索引只读访问点，不检查越界。
    const PointXYZI& operator[](std::size_t index) const {
      return points[index];
    }

    /// @brief 访问最后一个点，容器须非空。
    PointXYZI& back() {
      return points.back();
    }

    /// @brief 只读访问最后一个点，容器须非空。
    const PointXYZI& back() const {
      return points.back();
    }

    /// @brief 返回可修改迭代器的起点。
    auto begin() noexcept {
      return points.begin();
    }

    /// @brief 返回可修改迭代器的终点。
    auto end() noexcept {
      return points.end();
    }

    /// @brief 返回只读迭代器的起点。
    auto begin() const noexcept {
      return points.begin();
    }

    /// @brief 返回只读迭代器的终点。
    auto end() const noexcept {
      return points.end();
    }

    /// @brief 追加另一份点云，支持自追加。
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
}  // namespace pure_nav
