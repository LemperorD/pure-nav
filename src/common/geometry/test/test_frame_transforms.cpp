#include "geometry/frame_transforms.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>
using Tree = pure::common::FrameTransforms;
void check(bool value) { if (!value) throw std::runtime_error("transform check failed"); }
template<class F> void rejects(F f) {
  try { f(); } catch (const std::exception&) { return; }
  throw std::runtime_error("expected transform error");
}
int main() {
  try {
    Tree tree;
    auto map_from_base = Tree::Transform::Identity();
    map_from_base.translation() = Eigen::Vector3d(10, 2, 3);
    map_from_base.linear() = Eigen::AngleAxisd(std::acos(-1.) / 2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    auto base_from_lidar = Tree::Transform::Identity(); base_from_lidar.translation().x() = 1;
    tree.setTransform("map", "base", map_from_base);
    tree.setTransform("base", "lidar", base_from_lidar);
    const Eigen::Vector3d point(1, 0, 0);
    const auto mapped = tree.transformPoint("map", "lidar", point);
    check(mapped.isApprox(Eigen::Vector3d(10, 4, 3)));
    check(tree.transformPoint("lidar", "map", mapped).isApprox(point));
    check(tree.transformVector("map", "lidar", point).isApprox(Eigen::Vector3d(0, 1, 0)));
    check(tree.transformPose("map", "base", base_from_lidar).matrix().isApprox(tree.lookup("map", "lidar").matrix()));
    check(tree.lookup("base", "base").matrix().isIdentity());
    check(!tree.canTransform("camera", "map"));
    rejects([&] { tree.lookup("camera", "map"); });
    rejects([&] { tree.setTransform("lidar", "map", Tree::Transform::Identity()); });
    rejects([&] { tree.setTransform("base", "base", Tree::Transform::Identity()); });
    rejects([&] { tree.lookup("", "map"); });
    auto invalid = Tree::Transform::Identity(); invalid.linear()(0, 0) = 2;
    rejects([&] { tree.setTransform("map", "camera", invalid); });
    invalid = Tree::Transform::Identity(); invalid.linear()(0, 0) = -1;
    rejects([&] { tree.setTransform("map", "camera", invalid); });
    rejects([&] { tree.transformPoint("map", "base", Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN())); });
    tree.setTransform("map", "lidar", Tree::Transform::Identity());
    check(tree.lookup("map", "lidar").matrix().isIdentity());
    check(tree.lookup("map", "base").matrix().isApprox(map_from_base.matrix()));
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
