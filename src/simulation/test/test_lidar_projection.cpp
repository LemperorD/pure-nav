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

  void mid360NonRepetitivePattern() {
    simulation::Mid360ScanConfig cfg;
    cfg.samples_per_frame = 20000;
    constexpr int kAzBins = 360;
    constexpr int kElBins = 59;
    std::vector<bool> cumulative(kAzBins * kElBins, false);
    std::vector<bool> frame0(kAzBins * kElBins, false);
    std::vector<bool> frame1(kAzBins * kElBins, false);
    const double pi = std::acos(-1.);
    const double two_pi = 2.0 * pi;
    const double el_span = cfg.max_elevation_rad - cfg.min_elevation_rad;

    double cov_01 = 0.0;
    for (int frame = 0; frame < 10; ++frame) {
      const double t0 = frame * cfg.frame_duration_s;
      std::uint32_t prev_offset = 0;
      for (std::size_t i = 0; i < cfg.samples_per_frame; ++i) {
        const auto ray = simulation::sampleMid360Ray(t0, i, cfg);
        CHECK(ray.azimuth_rad >= 0.0 && ray.azimuth_rad < two_pi + 1e-12);
        CHECK(ray.elevation_rad >= cfg.min_elevation_rad - 1e-12
              && ray.elevation_rad <= cfg.max_elevation_rad + 1e-12);
        if (i > 0) {
          CHECK(ray.offset_ns >= prev_offset);
        }
        prev_offset = ray.offset_ns;
        const auto dir = simulation::mid360RayDirection(ray);
        CHECK_NEAR(dir.norm(), 1.0, 1e-12);
        const int az = std::clamp(
            static_cast<int>(ray.azimuth_rad / two_pi * kAzBins), 0,
            kAzBins - 1);
        const int el = std::clamp(
            static_cast<int>((ray.elevation_rad - cfg.min_elevation_rad)
                             / el_span * kElBins),
            0, kElBins - 1);
        const std::size_t cell = static_cast<std::size_t>(el * kAzBins + az);
        cumulative[cell] = true;
        if (frame == 0) {
          frame0[cell] = true;
        } else if (frame == 1) {
          frame1[cell] = true;
        }
      }
      if (frame == 0) {
        std::size_t hit = 0;
        for (bool b : cumulative) {
          hit += b ? 1 : 0;
        }
        cov_01 = static_cast<double>(hit)
               / static_cast<double>(cumulative.size());
      }
    }
    std::size_t cov_10_hits = 0;
    for (bool b : cumulative) {
      cov_10_hits += b ? 1 : 0;
    }
    const double cov_10 = static_cast<double>(cov_10_hits)
                        / static_cast<double>(cumulative.size());
    std::size_t both = 0;
    std::size_t f0_count = 0;
    for (std::size_t i = 0; i < frame0.size(); ++i) {
      f0_count += frame0[i] ? 1 : 0;
      both += (frame0[i] && frame1[i]) ? 1 : 0;
    }
    const double overlap = static_cast<double>(both)
                         / static_cast<double>(
                               std::max<std::size_t>(1, f0_count));
    CHECK(cov_01 > 0.35 && cov_01 < 0.70);
    CHECK(cov_10 > 0.95);
    CHECK(overlap < 0.70);

    // Edge-preserving GPU range lookup: foreground 2 m box vs background 10 m
    // wall must produce zero flying ghost points in (2.2 m, 9.8 m).
    gz::msgs::LaserScan msg;
    const uint32_t cols = 360;
    const uint32_t rows = 64;
    msg.set_count(cols);
    msg.set_vertical_count(rows);
    msg.set_angle_min(0.0);
    msg.set_angle_step(two_pi / cols);
    msg.set_vertical_angle_min(cfg.min_elevation_rad);
    msg.set_vertical_angle_step(el_span / (rows - 1));
    msg.set_range_min(0.1);
    msg.set_range_max(40.0);
    for (uint32_t r = 0; r < rows; ++r) {
      for (uint32_t c = 0; c < cols; ++c) {
        const bool fg = (c >= 60 && c <= 120 && r >= 10 && r <= 35);
        msg.add_ranges(fg ? 2.0 : 10.0);
        msg.add_intensities(1.0);
      }
    }
    core::Pose3D identity;
    const core::DataHeader header{500000000, 1, 1, core::Frame::kMap};
    const auto cloud = simulation::projectLidarScanNonRepetitive(
        msg, identity, header, 0.25, cfg);
    CHECK(cloud.complete);
    CHECK(cloud.points.size() == cfg.samples_per_frame);
    std::size_t fg_hits = 0, bg_hits = 0, ghost_hits = 0;
    for (const auto& pt : cloud.points) {
      const double dist = pt.position.cast<double>().norm();
      if (std::abs(dist - 2.0) < 0.05) {
        ++fg_hits;
      } else if (std::abs(dist - 10.0) < 0.05) {
        ++bg_hits;
      } else {
        ++ghost_hits;
      }
    }
    CHECK(fg_hits > 1000 && bg_hits > 10000);
    CHECK(ghost_hits == 0);
  }
}  // namespace

int main() {
  pure_nav_test::run("MID360 world registration", projection);
  pure_nav_test::run("Asynchronous acquisition pose", acquisitionTime);
  pure_nav_test::run("MID360 non-repetitive scan pattern",
                     mid360NonRepetitivePattern);
  return pure_nav_test::summary();
}
