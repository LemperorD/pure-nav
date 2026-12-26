#include "scene_ray.hpp"

#ifdef PURE_NAV_HAS_GAZEBO_SIM
#include <algorithm>
#include <cmath>
#include <gz/common/Mesh.hh>
#include <gz/common/MeshManager.hh>
#include <gz/common/SubMesh.hh>
#include <limits>
#include <sdf/Box.hh>
#include <sdf/Collision.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Geometry.hh>
#include <sdf/Link.hh>
#include <sdf/Mesh.hh>
#include <sdf/Model.hh>
#include <sdf/Plane.hh>
#include <sdf/SemanticPose.hh>
#include <stdexcept>

namespace pure::simulation {
  namespace {
    gz::math::Pose3d resolved(const sdf::SemanticPose& semantic) {
      gz::math::Pose3d pose;
      const auto errors = semantic.Resolve(pose);
      if (!errors.empty()) {
        throw std::runtime_error("cannot resolve collision pose: "
                                 + errors.front().Message());
      }
      return pose;
    }
  }  // namespace

  SceneRay::SceneRay(const sdf::World& world) {
    for (uint64_t i = 0; i < world.ModelCount(); ++i) {
      addModel(*world.ModelByIndex(i), {}, false);
    }
    if (triangles_.empty()) {
      throw std::runtime_error("world has no static collision surfaces");
    }
    build(0, triangles_.size());
  }

  void SceneRay::addModel(const sdf::Model& model,
                          const gz::math::Pose3d& parent, bool parent_static) {
    const auto pose = parent * resolved(model.SemanticPose());
    const bool is_static = parent_static || model.Static();
    if (is_static) {
      for (uint64_t i = 0; i < model.LinkCount(); ++i) {
        const auto& link = *model.LinkByIndex(i);
        const auto link_pose = pose * resolved(link.SemanticPose());
        for (uint64_t j = 0; j < link.CollisionCount(); ++j) {
          const auto& collision = *link.CollisionByIndex(j);
          const auto transform = link_pose * resolved(collision.SemanticPose());
          const auto& geometry = *collision.Geom();
          auto add = [&](gz::math::Vector3d a, gz::math::Vector3d b,
                         gz::math::Vector3d c) {
            triangles_.push_back({transform.CoordPositionAdd(a),
                                  transform.CoordPositionAdd(b),
                                  transform.CoordPositionAdd(c)});
          };
          if (const auto* mesh = geometry.MeshShape()) {
            if (!mesh->Submesh().empty()) {
              throw std::runtime_error(
                  "collision submesh selection unsupported");
            }
            const auto* data = gz::common::MeshManager::Instance()->Load(
                mesh->Uri());
            if (!data) {
              throw std::runtime_error("cannot load collision mesh: "
                                       + mesh->Uri());
            }
            for (unsigned int k = 0; k < data->SubMeshCount(); ++k) {
              const auto sub = data->SubMeshByIndex(k).lock();
              if (!sub
                  || sub->SubMeshPrimitiveType()
                         != gz::common::SubMesh::TRIANGLES) {
                throw std::runtime_error(
                    "collision mesh must contain triangles");
              }
              for (unsigned int t = 0; t + 2 < sub->IndexCount(); t += 3) {
                add(sub->Vertex(sub->Index(t)) * mesh->Scale(),
                    sub->Vertex(sub->Index(t + 1)) * mesh->Scale(),
                    sub->Vertex(sub->Index(t + 2)) * mesh->Scale());
              }
            }
          } else if (const auto* box = geometry.BoxShape()) {
            const auto h = box->Size() * .5;
            gz::math::Vector3d v[8];
            for (int k = 0; k < 8; ++k) {
              v[k] = {(k & 1) ? h.X() : -h.X(), (k & 2) ? h.Y() : -h.Y(),
                      (k & 4) ? h.Z() : -h.Z()};
            }
            constexpr int faces[12][3] = {
                {0, 1, 3},
                {0, 3, 2},
                {4, 6, 7},
                {4, 7, 5},
                {0, 4, 5},
                {0, 5, 1},
                {2, 3, 7},
                {2, 7, 6},
                {0, 2, 6},
                {0, 6, 4},
                {1, 5, 7},
                {1, 7, 3}
            };
            for (const auto& f : faces) {
              add(v[f[0]], v[f[1]], v[f[2]]);
            }
          } else if (const auto* cylinder = geometry.CylinderShape()) {
            // 静态夹具圆柱用分段三角网格近似，保证 CPU 真值射线和地形
            // 采样能看到与 GPU 雷达一致的碰撞表面。
            constexpr int kSegments = 32;
            const double radius = cylinder->Radius();
            const double half = cylinder->Length() * .5;
            for (int k = 0; k < kSegments; ++k) {
              const double a0 = 2.0 * std::acos(-1.0) * k / kSegments;
              const double a1 = 2.0 * std::acos(-1.0) * (k + 1) / kSegments;
              const gz::math::Vector3d p0(radius * std::cos(a0),
                                          radius * std::sin(a0), -half);
              const gz::math::Vector3d p1(radius * std::cos(a1),
                                          radius * std::sin(a1), -half);
              const gz::math::Vector3d q0(p0.X(), p0.Y(), half);
              const gz::math::Vector3d q1(p1.X(), p1.Y(), half);
              add(p0, p1, q1);
              add(p0, q1, q0);
              add({0, 0, half}, q1, q0);
              add({0, 0, -half}, p0, p1);
            }
          } else if (const auto* plane = geometry.PlaneShape()) {
            // Respect the finite plane extent and its normal, not just z=0.
            const auto n = plane->Normal().Normalized();
            const auto reference = std::abs(n.Y()) < .9
                                     ? gz::math::Vector3d::UnitY
                                     : gz::math::Vector3d::UnitX;
            const auto u = reference.Cross(n).Normalized() * plane->Size().X()
                         * .5;
            const auto v = n.Cross(u).Normalized() * plane->Size().Y() * .5;
            add(-u - v, u - v, u + v);
            add(-u - v, u + v, -u + v);
          } else {
            throw std::runtime_error(
                "static collision requires box, cylinder, plane or mesh");
          }
        }
      }
    }
    for (uint64_t i = 0; i < model.ModelCount(); ++i) {
      addModel(*model.ModelByIndex(i), pose, is_static);
    }
  }

  int SceneRay::build(std::size_t begin, std::size_t end) {
    const double inf = std::numeric_limits<double>::infinity();
    Node node{
        { inf,  inf,  inf},
        {-inf, -inf, -inf},
        begin, end
    };
    for (std::size_t i = begin; i < end; ++i) {
      for (const auto& point :
           {triangles_[i].a, triangles_[i].b, triangles_[i].c}) {
        node.min.Min(point);
        node.max.Max(point);
      }
    }
    const int index = static_cast<int>(nodes_.size());
    nodes_.push_back(node);
    if (end - begin > 8) {
      const auto size = node.max - node.min;
      int axis = size.Y() > size.X() ? 1 : 0;
      if (size.Z() > size[axis]) {
        axis = 2;
      }
      const auto middle = begin + (end - begin) / 2;
      std::nth_element(triangles_.begin() + begin, triangles_.begin() + middle,
                       triangles_.begin() + end,
                       [axis](const auto& a, const auto& b) {
                         return a.a[axis] + a.b[axis] + a.c[axis]
                              < b.a[axis] + b.b[axis] + b.c[axis];
                       });
      const int left = build(begin, middle);
      const int right = build(middle, end);
      nodes_[index].left = left;
      nodes_[index].right = right;
    }
    return index;
  }

  void SceneRay::SetPoints(gz::math::Vector3d from, gz::math::Vector3d to) {
    from_ = from;
    to_ = to;
  }

  void SceneRay::intersect(int index, const gz::math::Vector3d& direction,
                           double& distance, bool& hit,
                           gz::math::Vector3d* normal) const {
    const auto& node = nodes_[index];
    double lo = 0, hi = distance;
    for (int axis = 0; axis < 3; ++axis) {
      if (std::abs(direction[axis]) < 1e-12) {
        if (from_[axis] < node.min[axis] || from_[axis] > node.max[axis]) {
          return;
        }
      } else {
        double a = (node.min[axis] - from_[axis]) / direction[axis];
        double b = (node.max[axis] - from_[axis]) / direction[axis];
        if (a > b) {
          std::swap(a, b);
        }
        lo = std::max(lo, a);
        hi = std::min(hi, b);
        if (lo > hi) {
          return;
        }
      }
    }
    if (node.left >= 0) {
      intersect(node.left, direction, distance, hit, normal);
      intersect(node.right, direction, distance, hit, normal);
      return;
    }
    // Two-sided Möller–Trumbore intersection: STL winding must not hide floors.
    for (std::size_t i = node.begin; i < node.end; ++i) {
      const auto& t = triangles_[i];
      const auto e1 = t.b - t.a, e2 = t.c - t.a;
      const auto p = direction.Cross(e2);
      const double determinant = e1.Dot(p);
      if (std::abs(determinant) < 1e-12) {
        continue;
      }
      const auto s = from_ - t.a;
      const double u = s.Dot(p) / determinant;
      const auto q = s.Cross(e1);
      const double v = direction.Dot(q) / determinant;
      const double d = e2.Dot(q) / determinant;
      if (u >= -1e-10 && v >= -1e-10 && u + v <= 1 + 1e-10 && d >= 0
          && d <= distance) {
        distance = d;
        hit = true;
        if (normal) {
          *normal = e1.Cross(e2).Normalized();
          if (normal->Z() < 0) {
            *normal = -*normal;
          }
        }
      }
    }
  }

  void SceneRay::GetIntersection(double& distance, std::string& entity,
                                 gz::math::Vector3d* normal) const {
    distance = (to_ - from_).Length();
    entity.clear();
    if (distance <= 1e-12) {
      return;
    }
    bool hit = false;
    intersect(0, (to_ - from_) / distance, distance, hit, normal);
    if (hit) {
      entity = "static_collision";
    }
  }

  gz::math::Vector3d SceneRay::minimum() const {
    return nodes_.front().min;
  }
  gz::math::Vector3d SceneRay::maximum() const {
    return nodes_.front().max;
  }
}  // namespace pure::simulation
#endif
