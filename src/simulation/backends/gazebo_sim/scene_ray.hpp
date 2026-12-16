#pragma once

#ifdef PURE_NAV_HAS_GAZEBO_SIM
#include <gz/math/Pose3.hh>
#include <sdf/World.hh>
#include <string>
#include <vector>

namespace pure::simulation {
  /**
   * @brief 静态碰撞场景的 CPU 三角形射线查询，包含嵌套模型和语义位姿。
   * @note 构造时加载网格并构建 BVH；查询排除所有动态模型，供仿真真值使用。
   */
  class SceneRay {
  public:
    /// @brief 从已解析的世界加载盒体、平面和三角网格；不支持的几何抛异常。
    explicit SceneRay(const sdf::World& world);
    /// @brief 设置世界系有限线段，单位 m。
    void SetPoints(gz::math::Vector3d from, gz::math::Vector3d to);
    /** @brief 返回最近交点距起点的距离；无交点时 entity 为空。
     * @param[out] distance 沿射线的距离，m。
     * @param[out] entity 命中静态碰撞时为非空标识。
     * @param[out] normal 可选命中面的单位法向，统一朝上；无命中时不修改。
     */
    void GetIntersection(double& distance, std::string& entity,
                         gz::math::Vector3d* normal = nullptr) const;
    /// @brief 静态场景的世界系包围盒最小点。
    gz::math::Vector3d minimum() const;
    /// @brief 静态场景的世界系包围盒最大点。
    gz::math::Vector3d maximum() const;

  private:
    struct Triangle {
      gz::math::Vector3d a, b, c;
    };
    struct Node {
      gz::math::Vector3d min, max;
      std::size_t begin, end;
      int left = -1, right = -1;
    };
    void addModel(const sdf::Model& model, const gz::math::Pose3d& parent,
                  bool parent_static);
    int build(std::size_t begin, std::size_t end);
    void intersect(int node, const gz::math::Vector3d& direction,
                   double& distance, bool& hit,
                   gz::math::Vector3d* normal) const;
    std::vector<Triangle> triangles_;
    std::vector<Node> nodes_;
    gz::math::Vector3d from_, to_;
  };
}  // namespace pure::simulation
#endif
