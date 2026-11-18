#include "frame_transforms.hpp"
#include <mutex>
#include <queue>
#include <set>
#include <stdexcept>

namespace pure::common {
void FrameTransforms::validateFrame(const std::string& frame) {
  if (frame.empty() || frame.find('\0') != std::string::npos)
    throw std::invalid_argument("frame name must not be empty or contain NUL");
}
void FrameTransforms::validateTransform(const Transform& t) {
  const auto& r = t.linear();
  if (!t.matrix().allFinite() || !(r.transpose() * r).isApprox(Eigen::Matrix3d::Identity(), 1e-6)
      || std::abs(r.determinant() - 1) > 1e-6
      || !t.matrix().row(3).isApprox(Eigen::RowVector4d(0, 0, 0, 1), 1e-6))
    throw std::invalid_argument("transform must be a finite rigid isometry");
}
void FrameTransforms::setTransform(const std::string& parent, const std::string& child,
                                   const Transform& parent_from_child) {
  validateFrame(parent); validateFrame(child); validateTransform(parent_from_child);
  if (parent == child) throw std::invalid_argument("a frame cannot parent itself");
  std::unique_lock<std::shared_mutex> lock(mutex_);
  auto ancestor = parent;
  for (;;) {
    if (ancestor == child) throw std::invalid_argument("transform would create a cycle");
    const auto found = parents_.find(ancestor);
    if (found == parents_.end()) break;
    ancestor = found->second.parent;
  }
  parents_.insert_or_assign(child, Edge{parent, parent_from_child});
}
FrameTransforms::Transform FrameTransforms::lookup(const std::string& target, const std::string& source) const {
  validateFrame(target); validateFrame(source);
  if (target == source) return Transform::Identity();
  std::shared_lock<std::shared_mutex> lock(mutex_);
  std::queue<std::pair<std::string, Transform>> pending;
  std::set<std::string> visited{source};
  pending.emplace(source, Transform::Identity());
  while (!pending.empty()) {
    const auto current = pending.front(); pending.pop();
    for (const auto& entry : parents_) {
      const auto& child = entry.first;
      const auto& edge = entry.second;
      std::string neighbor;
      Transform neighbor_from_current;
      if (child == current.first) { neighbor = edge.parent; neighbor_from_current = edge.parent_from_child; }
      else if (edge.parent == current.first) { neighbor = child; neighbor_from_current = edge.parent_from_child.inverse(); }
      else continue;
      if (!visited.insert(neighbor).second) continue;
      const Transform neighbor_from_source = neighbor_from_current * current.second;
      if (neighbor == target) return neighbor_from_source;
      pending.emplace(neighbor, neighbor_from_source);
    }
  }
  throw std::out_of_range("no transform from " + source + " to " + target);
}
bool FrameTransforms::canTransform(const std::string& target, const std::string& source) const {
  try { lookup(target, source); return true; }
  catch (const std::out_of_range&) { return false; }
}
Eigen::Vector3d FrameTransforms::transformPoint(const std::string& target, const std::string& source,
                                               const Eigen::Vector3d& point) const {
  if (!point.allFinite()) throw std::invalid_argument("point must be finite");
  return lookup(target, source) * point;
}
Eigen::Vector3d FrameTransforms::transformVector(const std::string& target, const std::string& source,
                                                const Eigen::Vector3d& vector) const {
  if (!vector.allFinite()) throw std::invalid_argument("vector must be finite");
  return lookup(target, source).linear() * vector;
}
FrameTransforms::Transform FrameTransforms::transformPose(const std::string& target, const std::string& source,
                                                          const Transform& source_from_object) const {
  validateTransform(source_from_object);
  return lookup(target, source) * source_from_object;
}
} // namespace pure::common
