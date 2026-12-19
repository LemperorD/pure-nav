#include <cmath>
#include <stdexcept>

#include "geometry/transform_history.hpp"
#include "replay/timeline.hpp"

namespace {
  void check(bool value) {
    if (!value) {
      throw std::runtime_error("joint replay check failed");
    }
  }
  template <class Error, class Fn>
  void rejects(Fn fn) {
    try {
      fn();
    } catch (const Error&) {
      return;
    }
    throw std::runtime_error("missing replay error");
  }
}  // namespace
int main() {
  using namespace pure::common;
  using T = TransformHistory::Transform;
  Timeline timeline;
  timeline.add(2, {
                      { 50, 0, 7},
                      {100, 2, 7}
  });
  timeline.add(1, {
                      {  0, 1, 9},
                      {100, 2, 9}
  });
  auto events = timeline.events();
  check(events.size() == 4 && events[1].elapsed_ns == 50
        && events[1].stream == 2 && events[2].stream == 1
        && events[3].index == 1);
  rejects<std::invalid_argument>([&] {
    timeline.add(3, {
                        { 0, 1, 1},
                        {10, 2, 2}
    });
  });
  rejects<std::invalid_argument>([&] {
    timeline.add(3, {
                        {1, 1, 1},
                        {0, 2, 1}
    });
  });
  TransformHistory tree(2, 100);
  auto camera = T::Identity();
  camera.translation().x() = 1;
  tree.fixed("base", "camera", camera);
  auto end = T::Identity();
  end.translation().x() = 2;
  end.linear() = Eigen::AngleAxisd(std::acos(-1.0) / 2,
                                   Eigen::Vector3d::UnitZ())
                     .toRotationMatrix();
  // 离线回放先读入相邻位姿，按图像采样时刻查询。
  tree.push("odom", "base", 0, T::Identity());
  rejects<std::out_of_range>([&] { tree.lookup("odom", "camera", 50); });
  tree.push("odom", "base", 100, end);
  auto pose = tree.lookup("odom", "camera", events[1].header.stamp_ns);
  double h = std::sqrt(.5);
  check(pose.translation().isApprox(Eigen::Vector3d(1 + h, h, 0)));
  check((tree.lookup("camera", "odom", 50) * pose).matrix().isIdentity());
  rejects<std::invalid_argument>([&] { tree.fixed("camera", "odom", end); });
  rejects<std::invalid_argument>([&] { tree.push("odom", "base", 100, end); });
  tree.push("odom", "base", 300, end);
  rejects<std::out_of_range>([&] { tree.lookup("odom", "camera", 0); });
  rejects<std::out_of_range>([&] { tree.lookup("odom", "camera", 200); });
  check(tree.lookup("base", "camera", 200).matrix().isApprox(camera.matrix()));
  check(tree.lookup("odom", "base", 300).matrix().isApprox(end.matrix()));
}
