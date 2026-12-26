#include "simulation/backends/gazebo_sim/gazebo_sim.hpp"
#include "test_check.hpp"

void contracts() {
  using namespace pure::simulation;
  auto factory = makeFactory(PURE_NAV_GZ_CONFIG);
  auto sim = factory->createTypedProduct();
  CHECK(sim->backend() == pure::core::SimulationBackend::kGazeboSim);
  CHECK(!sim->running());
  sim->init();
  CHECK_NEAR(sim->state().time_s, .001, 1e-9);
  const auto initial = sim->state().pose.position;
  sim->start();
  for (int i = 0; i < 1000; ++i) {
    sim->step();
  }
  sim->setVelocity({.5, 0, 0}, pure::core::Vec3d::Zero());
  for (int i = 0; i < 1000; ++i) {
    sim->step();
  }
  auto& gz = dynamic_cast<GazeboSim&>(*sim);
  // 原始局部雷达扫描与独立 IMU 队列。
  const auto lidar_imu = gz.imuSamples("lidar_imu");
  const auto front_imu = gz.imuSamples("front_mid360_imu");
  const auto chassis_imu = gz.imuSamples("chassis_imu");
  CHECK(!lidar_imu.empty() && lidar_imu.size() == front_imu.size());
  CHECK(!chassis_imu.empty());
  CHECK(gz.imuSamples("unknown").empty());
  CHECK(lidar_imu.size() > 500);
  for (std::size_t i = 1; i < lidar_imu.size(); ++i) {
    CHECK(lidar_imu[i].header.stamp_ns > lidar_imu[i - 1].header.stamp_ns);
  }
  for (const auto& sample : lidar_imu) {
    CHECK(sample.header.frame == pure::core::Frame::kBase);
    CHECK(sample.acceleration.allFinite()
          && sample.angular_velocity.allFinite());
  }
  const auto& last_lidar_imu = lidar_imu.back();
  CHECK(std::abs(last_lidar_imu.acceleration.norm() - 9.81) < 1.0);
  CHECK(gz.controlState().has_lidar_imu);
  CHECK(gz.controlState().lidar_imu_pose.position.allFinite());
  CHECK(gz.controlState().lidar_imu_linear_velocity.allFinite());
  CHECK(gz.controlState().lidar_imu_angular_velocity.allFinite());

  pure::core::DataHeader raw_header{1000000000, 1, 1,
                                    pure::core::Frame::kLidar};
  LidarScanMeta raw_meta;
  const auto raw = gz.rawScan(raw_header, &raw_meta);
  CHECK(raw.has_value());
  if (raw) {
    CHECK(raw->header.frame == pure::core::Frame::kLidar);
    CHECK(raw->complete && !raw->points.empty());
    CHECK(raw_meta.local_frame && raw_meta.instantaneous_scan);
    CHECK(raw_meta.subscan_time_bias_s == 0.0);
    CHECK_NEAR(raw->end_ns, raw_header.stamp_ns, 1e-9);
    pure::core::Vec3d centroid = pure::core::Vec3d::Zero();
    for (const auto& point : raw->points) {
      const Eigen::Vector3d local(point.position.x(), point.position.y(),
                                  point.position.z());
      const double range = local.norm();
      CHECK(range >= 0.1 && range <= 40.5);
      centroid += local;
    }
    centroid /= static_cast<double>(raw->points.size());
    const auto sensor_pose = gz.controlState().lidar_imu_pose;
    // 局部点云不应携带雷达世界位置（若误投到世界系，质心会靠近世界位姿）。
    pure::core::Vec3d lidar_world = sensor_pose.position;
    for (const auto& frame : gz.controlState().frames) {
      if (frame.first == "lidar") {
        lidar_world = frame.second.position;
      }
    }
    CHECK((centroid - lidar_world).norm() > 1.0);
  }
  CHECK_NEAR(sim->state().time_s, 2.001, 1e-8);
  CHECK(sim->state().pose.position.x() > initial.x() + .05);
  pure::core::DataHeader h{1000000000, 1, 1, pure::core::Frame::kMap};
  pure::core::PointCloudMap nonstatic_returns;
  CHECK(gz.lidar(h, &nonstatic_returns).points.size() > 100);
  CHECK(nonstatic_returns.complete);
  CHECK(nonstatic_returns.points.empty());
  sim->setVelocity(pure::core::Vec3d::Zero(), pure::core::Vec3d::Zero());
  for (int i = 0; i < 500; ++i) {
    sim->step();
  }
  const auto terrain = gz.terrainTruth(h);
  const auto& grid = terrain.surface;
  CHECK(grid.valid());
  const auto p = sim->state().pose.position;
  const auto x = static_cast<std::size_t>((p.x() - grid.origin.x)
                                          / grid.resolution_m);
  const auto y = static_cast<std::size_t>((p.y() - grid.origin.y)
                                          / grid.resolution_m);
  CHECK(grid.at(x, y).support == pure::core::GroundSupport::kSupported);
  CHECK_NEAR(grid.at(x, y).ground_z, .5, .03);
  CHECK(grid.at(x, y).traversal == pure::core::Traversability::kTraversable);
  CHECK(gz.controlState().chassis_link == "chassis");
  CHECK(gz.controlState().canonical_link == "chassis");
  CHECK_NEAR(gz.controlState().gimbal_yaw_rad, 0.0, .03);
  const auto before_lateral = sim->state().pose.position;
  sim->setVelocity({0, -.1, 0}, pure::core::Vec3d::Zero());
  for (int i = 0; i < 1500; ++i) {
    sim->step();
  }
  CHECK(sim->state().linear_velocity.y() < -.08);
  CHECK(sim->state().pose.position.y() < before_lateral.y() - .06);
  CHECK_NEAR(gz.controlState().gimbal_yaw_rad, 0.0, .03);
  sim->setVelocity(pure::core::Vec3d::Zero(), pure::core::Vec3d::Zero());
  for (int i = 0; i < 500; ++i) {
    sim->step();
  }
  const auto before = sim->state().pose;
  gz.setGimbal(.5, .2);
  for (int i = 0; i < 2000; ++i) {
    sim->step();
  }
  CHECK_NEAR(gz.controlState().gimbal_yaw_rad, .5, .03);
  CHECK_NEAR(gz.controlState().gimbal_pitch_rad, .2, .03);
  bool mount = false, rotating = false;
  for (const auto& frame : gz.controlState().frames) {
    if (frame.first == "gimbal") {
      CHECK(frame.second.orientation.angularDistance(
                sim->state().pose.orientation)
            < .03);
      mount = true;
    }
    if (frame.first == "gimbal_yaw") {
      CHECK(frame.second.orientation.angularDistance(
                sim->state().pose.orientation)
            > .4);
      rotating = true;
    }
  }
  CHECK(mount && rotating);
  CHECK((sim->state().pose.position - before.position).head<2>().norm() < .05);
  const auto before_rotation = sim->state().pose.orientation;
  sim->setVelocity(pure::core::Vec3d::Zero(), {0, 0, .4});
  for (int i = 0; i < 1000; ++i) {
    sim->step();
  }
  CHECK(before_rotation.angularDistance(sim->state().pose.orientation) > .2);
  CHECK_NEAR(gz.controlState().gimbal_yaw_rad, .5, .04);
  CHECK_NEAR(gz.controlState().gimbal_pitch_rad, .2, .04);
  sim->stop();
  CHECK(!sim->running());
  sim->init();
  CHECK_NEAR(sim->state().time_s, .001, 1e-9);
  CHECK_NEAR(sim->state().pose.position.x(), initial.x(), 1e-9);
}
int main() {
  pure_nav_test::run("Gazebo Sim contracts", contracts);
  return pure_nav_test::summary();
}
