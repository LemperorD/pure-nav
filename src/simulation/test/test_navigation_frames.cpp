#include "simulation/bridge/navigation_frames.hpp"
#include "test_check.hpp"

namespace {
  template <class F>
  void rejects(F&& f) {
    bool rejected = false;
    try {
      f();
    } catch (const std::exception&) {
      rejected = true;
    }
    CHECK(rejected);
  }

  void alignment() {
    using namespace pure;
    simulation::NavigationFrames frames(.076);
    core::SimulationState truth;
    const core::DataHeader header{1000000000, 7, 42, core::Frame::kOdom};
    rejects([&] { frames.odometry(truth, header); });
    rejects([&] { frames.mapFromOdom(); });

    // 红/蓝方以及带横滚俯仰的非零出生位姿，均不可变成 odom 的零位姿。
    for (const double yaw : {0., 3.14, -1.2}) {
      truth.pose.position = yaw == 0. ? core::Vec3d(-4.8, 3.5, .576)
                                      : core::Vec3d(4.8, -3.5, .576);
      truth.pose.orientation = core::Quaterniond(
          Eigen::AngleAxisd(yaw, core::Vec3d::UnitZ())
          * Eigen::AngleAxisd(.12, core::Vec3d::UnitY())
          * Eigen::AngleAxisd(-.08, core::Vec3d::UnitX()));
      frames.initialize(truth);
      const auto first = frames.odometry(truth, header);
      CHECK_NEAR(first.pose.position.x(), truth.pose.position.x(), 1e-12);
      CHECK_NEAR(first.pose.position.y(), truth.pose.position.y(), 1e-12);
      CHECK_NEAR(first.pose.position.z(), .5, 1e-12);
      CHECK(first.pose.orientation.angularDistance(truth.pose.orientation)
            < 1e-12);
      CHECK(frames.mapFromOdom().position.norm() == 0);
      CHECK(frames.mapFromOdom().orientation.angularDistance(
                core::Quaterniond::Identity())
            == 0);

      // 在出生航向下前进并转向。Map、Odom、物理足底必须仍处于同一点，
      // 不可把出生 yaw 重复应用到世界速度或世界位移。
      truth.pose.position += truth.pose.orientation * core::Vec3d(1., .4, 0.);
      truth.pose.orientation = truth.pose.orientation
                             * core::Quaterniond(
                                   Eigen::AngleAxisd(.4, core::Vec3d::UnitZ()));
      truth.linear_velocity = {-.6, .2, .1};
      truth.angular_velocity = {.1, -.2, .4};
      const auto odom = frames.odometry(truth, header);
      const auto map = frames.mapState(odom);
      const auto expected = frames.basePose(truth);
      CHECK((map.pose.position - expected.position).norm() < 1e-12);
      CHECK(map.pose.orientation.angularDistance(expected.orientation) < 1e-12);
      CHECK((map.pose.position - odom.pose.position).norm() == 0);
      CHECK(map.header.frame == core::Frame::kMap);
      CHECK(odom.header.frame == core::Frame::kOdom);
      CHECK(map.header.session == 42 && map.scan_session == 42);
      CHECK(map.header.sequence == 7 && map.scan_sequence == 7);
      CHECK(map.header.stamp_ns == header.stamp_ns);
      CHECK(map.valid_until_ns == 1300000000);
      CHECK((map.linear_velocity - truth.linear_velocity).norm() == 0);
      CHECK(
          (map.pose.orientation * map.angular_velocity - truth.angular_velocity)
              .norm()
          < 1e-12);
      rejects([&] { frames.mapState(map); });
    }

    // 切换世界/出生点后重新初始化，不能保留上一次的出生偏移。
    truth = {};
    truth.pose.position.z() = .076;
    frames.initialize(truth);
    CHECK(frames.odometry(truth, header).pose.position.norm() < 1e-12);
    truth.pose.orientation.coeffs().setZero();
    rejects([&] { frames.initialize(truth); });
    rejects([&] { frames.mapFromOdom(); });
  }
}  // namespace

int main() {
  pure_nav_test::run("Simulation initial frame alignment", alignment);
  return pure_nav_test::summary();
}
