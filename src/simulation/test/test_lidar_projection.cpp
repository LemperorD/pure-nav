#include <cmath>
#include <limits>

#include "simulation/backends/gazebo_sim/lidar_projection.hpp"
#include "test_check.hpp"

namespace {
  using namespace pure;
  void projection() {
    const double pi = std::acos(-1.);
    // MID360's actual mount: translated from chassis, rolled -10 degrees and
    // yawed -90 degrees. A forward ray must land toward world -Y, not +X.
    core::Pose3D sensor;
    sensor.position = {-4.575, 3.5, .683};
    sensor.orientation = Eigen::AngleAxisd(-pi / 2, core::Vec3d::UnitZ())
                       * Eigen::AngleAxisd(-pi / 18, core::Vec3d::UnitX());
    gz::msgs::LaserScan message;
    message.set_count(2);
    message.set_vertical_count(2);
    message.set_angle_min(0);
    message.set_angle_step(pi / 2);
    message.set_vertical_angle_min(0);
    message.set_vertical_angle_step(pi / 6);
    message.set_range_min(.1);
    message.set_range_max(40);
    for (int i = 0; i < 4; ++i) {
      message.add_ranges(2);
      message.add_intensities(7 + i);
    }
    // Reproduce the faulty runtime message: local identity pose labelled as
    // world_pose. Its values must not override the ECM transform.
    message.mutable_world_pose()->mutable_orientation()->set_w(1);
    const core::DataHeader header{1234, 2, 3, core::Frame::kMap};
    const auto cloud = simulation::projectLidarScan(message, sensor, header);
    CHECK(cloud.complete);
    CHECK(cloud.points.size() == 4);
    CHECK(cloud.header.stamp_ns == 1234);
    CHECK_NEAR(static_cast<double>(cloud.points[0].position.x()), -4.575, 1e-6);
    CHECK_NEAR(static_cast<double>(cloud.points[0].position.y()), 1.5, 1e-6);
    CHECK_NEAR(static_cast<double>(cloud.points[0].position.z()), .683, 1e-6);
    CHECK_NEAR(static_cast<double>(cloud.points[1].position.x()),
               -4.575 + 2 * std::cos(pi / 18), 1e-6);
    CHECK_NEAR(static_cast<double>(cloud.points[1].position.z()),
               .683 - 2 * std::sin(pi / 18), 1e-6);
    CHECK_NEAR(static_cast<double>(cloud.points[2].position.y()),
               3.5 - std::sqrt(3.), 1e-6);
    CHECK_NEAR(static_cast<double>(cloud.points[2].position.z()),
               .683 + std::cos(pi / 18), 1e-6);
    CHECK_NEAR(static_cast<double>(cloud.points[3].intensity), 10., 1e-6);
    message.set_ranges(0, std::numeric_limits<double>::infinity());
    CHECK(simulation::projectLidarScan(message, sensor, header).points.size()
          == 3);
    message.set_count(3);
    CHECK(!simulation::projectLidarScan(message, sensor, header).complete);
  }

  void acquisitionTime() {
    simulation::LidarPoseHistory history;
    CHECK(!history.at(0));
    core::Pose3D a, b;
    a.position = {-4.8, 3.5, .683};
    b.position = {-2.8, 5.5, .683};
    b.orientation = Eigen::AngleAxisd(std::acos(-1.) / 2, core::Vec3d::UnitZ());
    history.record(1, a);
    history.record(2, b);
    CHECK(!history.at(.9));
    CHECK(!history.at(2.1));
    CHECK(!history.at(std::numeric_limits<double>::quiet_NaN()));
    const auto middle = history.at(1.5);
    CHECK(middle.has_value());
    CHECK_NEAR(middle->position.x(), -3.8, 1e-9);
    CHECK_NEAR(middle->position.y(), 4.5, 1e-9);
    const auto forward = middle->orientation * core::Vec3d::UnitX();
    CHECK_NEAR(forward.x(), std::sqrt(.5), 1e-9);
    CHECK_NEAR(forward.y(), std::sqrt(.5), 1e-9);
    CHECK_NEAR(history.at(1)->position.x(), -4.8, 1e-9);
    CHECK_NEAR(history.at(2)->position.x(), -2.8, 1e-9);
    history.record(2, a);
    CHECK_NEAR(history.at(2)->position.x(), -4.8, 1e-9);
    history.record(0, b);
    CHECK(!history.at(1));
    for (int i = 1; i <= 4000; ++i) {
      history.record(i * .001, a);
    }
    CHECK(!history.at(1));
    CHECK(history.at(3.8).has_value());
  }
}  // namespace

int main() {
  pure_nav_test::run("MID360 world registration", projection);
  pure_nav_test::run("Asynchronous acquisition pose", acquisitionTime);
  return pure_nav_test::summary();
}
