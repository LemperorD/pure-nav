#include <sdf/Root.hh>

#include "simulation/backends/gazebo_sim/scene_ray.hpp"
#include "simulation/backends/gazebo_sim/terrain_truth.hpp"
#include "test_check.hpp"

void contracts() {
  // Resolve a mesh in a nested static model through a named frame, collision
  // offset and non-unit scale. A dynamic body above it must not hide the hit.
  const std::string xml = R"(<sdf version='1.9'><world name='test'>
    <model name='static'><static>true</static><pose>10 20 0 0 0 0</pose>
      <frame name='anchor'><pose>0 0 2 0 0 0</pose></frame>
      <model name='nested'><pose relative_to='anchor'>0 0 1 0 0 0</pose>
        <link name='body'><collision name='mesh'><pose>0 0 1 0 0 0</pose>
          <geometry><mesh><uri>)"
                        + std::string(PURE_NAV_RAY_MESH) + R"(</uri>
            <scale>2 3 1</scale></mesh></geometry>
        </collision></link>
      </model>
    </model>
    <model name='dynamic'><pose>11 21 6 0 0 0</pose><link name='body'>
      <collision name='box'><geometry><box><size>1 1 1</size></box></geometry></collision>
    </link></model>
    <model name='floor'><static>true</static><link name='body'>
      <collision name='plane'><geometry><plane><normal>0 0 1</normal>
        <size>2 4</size></plane></geometry></collision>
    </link></model>
  </world></sdf>)";
  sdf::Root root;
  CHECK(root.LoadSdfString(xml).empty());
  pure::simulation::SceneRay ray(*root.WorldByIndex(0));
  double distance;
  std::string entity;
  ray.SetPoints({11, 21, 8}, {11, 21, 0});
  ray.GetIntersection(distance, entity);
  CHECK(!entity.empty());
  CHECK_NEAR(distance, 4., 1e-9);
  ray.SetPoints({11, 21, 0}, {11, 21, 8});
  ray.GetIntersection(distance, entity);
  CHECK(!entity.empty());
  CHECK_NEAR(distance, 4., 1e-9);
  ray.SetPoints({11, 21, 8}, {11, 21, 5});
  ray.GetIntersection(distance, entity);
  CHECK(entity.empty());
  ray.SetPoints({13, 21, 8}, {13, 21, -1});
  ray.GetIntersection(distance, entity);
  CHECK(entity.empty());
  ray.SetPoints({0, 0, 1}, {0, 0, -1});
  ray.GetIntersection(distance, entity);
  CHECK(!entity.empty());
  CHECK_NEAR(distance, 1., 1e-9);
  ray.SetPoints({0, 1.5, 1}, {0, 1.5, -1});
  ray.GetIntersection(distance, entity);
  CHECK(!entity.empty());
  ray.SetPoints({2, 0, 1}, {2, 0, -1});
  ray.GetIntersection(distance, entity);
  CHECK(entity.empty());
  CHECK_NEAR(ray.maximum().Z(), 4., 1e-9);
  CHECK_NEAR(ray.maximum().Y(), 23., 1e-9);
}
void terrainContracts() {
  const std::string xml = R"(<sdf version='1.9'><world name='terrain'>
    <model name='floor'><static>true</static><link name='body'>
      <collision name='plane'><geometry><plane><normal>0 0 1</normal><size>8 8</size></plane></geometry></collision>
    </link></model>
    <model name='ramp'><static>true</static><pose>0 0 .1 0 -.1 0</pose><link name='body'>
      <collision name='box'><geometry><box><size>2 1 .05</size></box></geometry></collision>
    </link></model>
    <model name='roof'><static>true</static><pose>2 0 1 0 0 0</pose><link name='body'>
      <collision name='box'><geometry><box><size>1 1 .1</size></box></geometry></collision>
    </link></model>
  </world></sdf>)";
  sdf::Root root;
  CHECK(root.LoadSdfString(xml).empty());
  pure::simulation::SceneRay ray(*root.WorldByIndex(0));
  pure::core::DataHeader header{1000000000, 1, 1, pure::core::Frame::kMap};
  const auto grid = pure::simulation::sampleTerrainTruth(ray, header, 0);
  std::size_t slopes = 0, passages = 0;
  for (const auto& cell : grid.cells) {
    if (cell.type == pure::core::TerrainType::kSlope) {
      ++slopes;
      CHECK_NEAR(cell.slope_rad, .1, 1e-6);
      CHECK(cell.support == pure::core::GroundSupport::kSupported);
    }
    if (cell.type == pure::core::TerrainType::kPassage) {
      ++passages;
      CHECK_NEAR(cell.clearance_m, .95, 1e-6);
      CHECK(cell.traversal == pure::core::Traversability::kRestricted);
    }
  }
  CHECK(slopes > 10);
  CHECK(passages > 5);
}
int main() {
  pure_nav_test::run("Static scene mesh rays", contracts);
  pure_nav_test::run("Slope and supported opening truth", terrainContracts);
  return pure_nav_test::summary();
}
