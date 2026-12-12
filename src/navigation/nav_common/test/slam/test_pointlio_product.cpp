#include "slam/Point-LIO-new/voxel_index.hpp"
#include "test_helpers.hpp"

namespace {
  namespace pointlio = pure::slam::pointlio_new;

  void checkNeighborhood() {
    slam::Config config;
    config.index_resolution_m = .5;
    auto index = pointlio::makeVoxelIndex(config);
    check(index->minimumNeighbors() == 5 && !index->refinesPoints(),
          "point matching requires five distinct map samples");
    const core::Vec3d origin = core::Vec3d::Zero();
    check(index->nearest(origin, 1.).count == 0, "empty index");

    // x = -0.625 属于 -2 格，x = 1 属于 +2 格。半径再大也只查一圈。
    index->add({
        {-.625F,   0,   0},
        {     1,   0,   0},
        {  -.5F,   0,   0},
        {   .5F, .5F, .5F}
    });
    const auto neighbors = index->nearest(origin, 2.);
    check(neighbors.count == 2 && neighbors.points[0].x() == -.5
              && neighbors.points[1] == core::Vec3d(.5, .5, .5),
          "negative coordinates or diagonal cell");
    check(index->nearest(origin, .5).count == 0, "radius is exclusive");

    // 第二批中同一格有多个样本，距离更近的点应替换前面格的远点。
    index->add({
        { .25F,      0,       0},
        {.125F,      0,       0},
        {.375F,      0,       0},
        {    0, .0625F,       0},
        {    0,      0,  .1875F},
        {    0,      0, -.3125F}
    });
    const auto closest = index->nearest(origin, 2.);
    check(closest.count == 5, "neighbor limit");
    for (int i = 0; i < closest.count; ++i) {
      check(closest.points[i].norm() == (i + 1) / 16.,
            "nearest five across cells");
    }
    auto other = pointlio::makeVoxelIndex(config);
    check(other->nearest(origin, 2.).count == 0,
          "shared index between instances");
  }

  void checkModelSelection() {
    auto profile = YAML::LoadFile(slam::defaultConfigPath("pointlio").string());
    auto create = [&] {
      return slam::makeFactory(configurationFiles().save(profile));
    };
    auto solver = profile["solver"];
    solver.remove("imu_model");
    solver.remove("gyro_saturation_rps");
    solver.remove("acceleration_saturation_mps2");
    check(create() != nullptr, "default input model");
    solver["imu_model"] = "unknown";
    rejects(create);
    solver["imu_model"] = "output";
    check(create() != nullptr, "default output limits");
    solver["gyro_saturation_rps"] = 0.;
    rejects(create);
    solver["gyro_saturation_rps"] = 10.;
    solver["acceleration_saturation_mps2"] = -1.;
    rejects(create);
  }
}  // namespace

int main() {
  try {
    checkNeighborhood();
    checkModelSelection();
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
