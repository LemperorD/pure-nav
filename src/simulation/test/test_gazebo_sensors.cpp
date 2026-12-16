#include <gz/msgs/image.pb.h>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/laserscan.pb.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <gz/transport/Node.hh>
#include <iostream>
#include <thread>

#include "simulation/backends/gazebo_sim/gazebo_sim.hpp"

int main() {
  using namespace pure;
  try {
    auto config = simulation::loadConfig();
    config.render_sensors = true;
    std::atomic<int> scans{0}, imus{0}, images{0}, returns{0};
    gz::transport::Node node;
    node.Subscribe<gz::msgs::LaserScan>(
        "/model/" + config.model + "/mid360/scan",
        [&](const gz::msgs::LaserScan& scan) {
          int valid = 0;
          for (auto range : scan.ranges()) {
            if (std::isfinite(range) && range >= .1 && range <= 40) {
              ++valid;
            }
          }
          returns = valid;
          ++scans;
        });
    node.Subscribe<gz::msgs::IMU>("/model/" + config.model + "/mid360/imu",
                                  [&](const gz::msgs::IMU&) { ++imus; });
    node.Subscribe<gz::msgs::Image>(
        "/world/pure_nav_rmul_2026/model/" + config.model
            + "/link/front_industrial_camera/sensor/front_industrial_camera/image",
        [&](const gz::msgs::Image& image) {
          if (image.width() == 1920 && image.height() == 1080
              && !image.data().empty()) {
            ++images;
          }
        });
    simulation::GazeboSim robot(config);
    robot.init();
    robot.start();
    const auto deadline = std::chrono::steady_clock::now()
                        + std::chrono::seconds(45);
    core::Pose3D drive_start;
    bool driving = false;
    int checked_scans = 0, last_checked = 0;
    while (std::chrono::steady_clock::now() < deadline) {
      robot.step();
      const auto state = robot.state();
      if (!driving && state.time_s >= .8) {
        drive_start = state.pose;
        robot.setVelocity({.25, 0, 0}, {0, 0, .35});
        driving = true;
      }
      const int received = scans.load();
      if (received >= 3 && received > last_checked && imus >= 3 && images >= 3
          && returns > 100) {
        core::DataHeader header{1000000000, 1, 1, core::Frame::kMap};
        const auto cloud = robot.lidar(header);
        if (!cloud.complete || cloud.points.size() < 10000) {
          continue;
        }
        // Count-only checks missed lidar-local points incorrectly labelled Map.
        // RMUL 2026's original world mesh bounds include its link translation.
        std::size_t inside = 0, floor = 0;
        for (const auto& point : cloud.points) {
          const auto& p = point.position;
          if (p.x() >= -6.05 && p.x() <= 7.05 && p.y() >= -4.55 && p.y() <= 4.55
              && p.z() >= -.05 && p.z() <= 5.55) {
            ++inside;
          }
          if (std::abs(p.z() - .5) < .03) {
            ++floor;
          }
        }
        if (inside < .99 * cloud.points.size()
            || floor < .01 * cloud.points.size()) {
          std::cerr << "Map registration failed: inside=" << inside
                    << " floor=" << floor << " total=" << cloud.points.size()
                    << '\n';
          return 3;
        }
        last_checked = received;
        ++checked_scans;
        if (!driving || state.time_s < 2.8) {
          continue;
        }
        const double distance =
            (state.pose.position - drive_start.position).head<2>().norm();
        const double rotation = drive_start.orientation.angularDistance(
            state.pose.orientation);
        if (checked_scans < 10 || distance < .15 || rotation < .3) {
          std::cerr << "Moving scan check failed: frames=" << checked_scans
                    << " distance=" << distance << " rotation=" << rotation
                    << '\n';
          return 4;
        }
        std::cout << "native_map_points=" << cloud.points.size() << " ";
        std::cout << "GPU MID360 scans=" << scans
                  << " valid_returns=" << returns << " IMU=" << imus
                  << " camera_frames=" << images
                  << " checked_map_scans=" << checked_scans
                  << " inside_field=" << inside << " floor_points=" << floor
                  << " motion_m=" << distance << " rotation_rad=" << rotation
                  << '\n';
        robot.stop();
        return 0;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    std::cerr << "Sensor timeout: scans=" << scans << " returns=" << returns
              << " IMU=" << imus << " camera=" << images << '\n';
    return 2;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
