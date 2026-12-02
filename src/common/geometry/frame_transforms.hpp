#pragma once
#include <Eigen/Geometry>
#include <map>
#include <shared_mutex>
#include <string>

namespace pure::common {
// Thread-safe tree of rigid transforms. Each child has one parent; a stored
// parent_from_child maps coordinates from the child frame into the parent.
// Frame names and this utility are independent of navigation/core message types.
class FrameTransforms {
public:
  using Transform = Eigen::Isometry3d;
  void setTransform(const std::string& parent, const std::string& child,
                    const Transform& parent_from_child);
  Transform lookup(const std::string& target, const std::string& source) const;
  bool canTransform(const std::string& target, const std::string& source) const;
  Eigen::Vector3d transformPoint(const std::string& target, const std::string& source,
                                 const Eigen::Vector3d& point) const;
  Eigen::Vector3d transformVector(const std::string& target, const std::string& source,
                                  const Eigen::Vector3d& vector) const;
  Transform transformPose(const std::string& target, const std::string& source,
                          const Transform& source_from_object) const;
private:
  struct Edge { std::string parent; Transform parent_from_child; };
  static void validateFrame(const std::string& frame);
  static void validateTransform(const Transform& transform);
  mutable std::shared_mutex mutex_;
  std::map<std::string, Edge> parents_;
};
} // namespace pure::common
