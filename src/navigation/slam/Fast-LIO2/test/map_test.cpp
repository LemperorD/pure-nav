#include <cmath>
#include <memory>

#include "Exp_mat.h"
#include "common_lib.h"
#include "ikd-Tree/ikd_Tree.h"

int main() {
  // 节点日志队列很大，把树放在堆上。五个点均位于 z = 1 的平面。
  auto tree = std::make_unique<KD_TREE<PointType>>();
  PointVector points;
  for (int i = 0; i < NUM_MATCH_POINTS; ++i) {
    PointType point{};
    point.x = i % 2;
    point.y = i / 2;
    point.z = 1;
    points.push_back(point);
  }
  tree->Build(points);
  PointVector neighbors;
  std::vector<float> distances;
  tree->Nearest_Search(PointType{}, NUM_MATCH_POINTS, neighbors, distances);
  if (neighbors.size() != NUM_MATCH_POINTS
      || distances.size() != NUM_MATCH_POINTS || distances.front() != 1.0f
      || distances.back() != 5.0f) {
    return 1;
  }

  Eigen::Vector4d plane;
  if (!esti_plane(plane, neighbors, 1e-6) || !plane.allFinite()
      || std::abs(plane[2] + 1.0) > 1e-6 || std::abs(plane[3] - 1.0) > 1e-6) {
    return 2;
  }
  // 用非对称旋转检查行列顺序，单位阵无法暴露转置问题。
  const V3D angular_rate(0, 0, 1);
  const M3D rotation = Exp(angular_rate, 0.1);
  const auto pose = set_pose6d(0.1, Zero3d, angular_rate, Zero3d, Zero3d,
                               rotation);
  if (pose.offset_time != 0.1 || pose.rot[1] != rotation(0, 1)) {
    return 3;
  }
  return 0;
}
