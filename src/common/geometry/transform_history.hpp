#pragma once
#include <algorithm>
#include <deque>
#include <iterator>
#include <mutex>
#include <stdexcept>

#include "../../core/data/type_alias.hpp"
#include "frame_transforms.hpp"

namespace pure::common {
  /// @brief 每个回放时段或在线会话持有一棵树。线程安全，边方向为
  /// parent_from_child。 时间单位
  /// ns。时钟重置或标定切换时新建实例，禁止跨时段插值。
  class TransformHistory {
  public:
    using Transform = FrameTransforms::Transform;
    /// @brief 每条动态边最多保留 capacity 个样本。禁止跨越大于 max_gap_ns
    /// 的空洞。
    TransformHistory(std::size_t capacity, core::Timestamp max_gap_ns)
        : capacity_(capacity), gap_(max_gap_ns) {
      if (capacity < 2 || gap_ <= 0) {
        throw std::invalid_argument("invalid transform history limits");
      }
    }
    /// @brief 注册固定外参。重复子节点或环会抛出 invalid_argument。
    void fixed(const std::string& parent, const std::string& child,
               const Transform& pose) {
      std::unique_lock lock(mutex_);
      if (edges_.count(child)) {
        throw std::invalid_argument("duplicate transform child");
      }
      topology_.setTransform(parent, child, pose);
      edges_.emplace(child, Edge{parent, true, {{0, pose}}});
    }
    /// @brief 追加动态位姿。同一边必须严格递增且父节点不可变。
    void push(const std::string& parent, const std::string& child,
              core::Timestamp stamp, const Transform& pose) {
      std::unique_lock lock(mutex_);
      auto it = edges_.find(child);
      if (stamp < 0
          || (it != edges_.end()
              && (it->second.fixed || it->second.parent != parent
                  || it->second.samples.back().stamp >= stamp))) {
        throw std::invalid_argument("invalid transform source or time");
      }
      topology_.setTransform(parent, child, pose);
      auto& samples = edges_.try_emplace(child, Edge{parent, false, {}})
                          .first->second.samples;
      samples.push_back({stamp, pose});
      if (samples.size() > capacity_) {
        samples.pop_front();
      }
    }
    /// @brief 同时刻沿路径组合。平移线性插值，旋转 SLERP。禁止外推。
    /// @throws std::out_of_range 路径不存在、历史不足或采样间隔超限。
    Transform lookup(const std::string& target, const std::string& source,
                     core::Timestamp stamp) const {
      if (stamp < 0) {
        throw std::invalid_argument("negative transform time");
      }
      std::shared_lock lock(mutex_);
      FrameTransforms snapshot;
      for (const auto& [child, edge] : edges_) {
        const auto& samples = edge.samples;
        if (edge.fixed) {
          snapshot.setTransform(edge.parent, child, samples.front().pose);
          continue;
        }
        auto hi = std::lower_bound(
            samples.begin(), samples.end(), stamp,
            [](const Sample& a, core::Timestamp b) { return a.stamp < b; });
        if (hi == samples.end()) {
          continue;
        }
        if (hi->stamp == stamp) {
          snapshot.setTransform(edge.parent, child, hi->pose);
          continue;
        }
        if (hi == samples.begin()) {
          continue;
        }
        const auto& lo = *std::prev(hi);
        const auto dt = hi->stamp - lo.stamp;
        if (dt > gap_) {
          continue;
        }
        double u = double(stamp - lo.stamp) / dt;
        auto pose = Transform::Identity();
        pose.translation() = (1 - u) * lo.pose.translation()
                           + u * hi->pose.translation();
        pose.linear() =
            Eigen::Quaterniond(lo.pose.linear())
                .normalized()
                .slerp(u, Eigen::Quaterniond(hi->pose.linear()).normalized())
                .toRotationMatrix();
        snapshot.setTransform(edge.parent, child, pose);
      }
      return snapshot.lookup(target, source);
    }

  private:
    struct Sample {
      core::Timestamp stamp;
      Transform pose;
    };
    struct Edge {
      std::string parent;
      bool fixed;
      std::deque<Sample> samples;
    };
    mutable std::shared_mutex mutex_;
    FrameTransforms topology_;
    std::map<std::string, Edge> edges_;
    std::size_t capacity_;
    core::Timestamp gap_;
  };
}  // namespace pure::common
