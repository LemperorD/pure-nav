#include <gz/msgs/image.pb.h>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/laserscan.pb.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <gz/transport/Node.hh>
#include <iostream>
#include <thread>

#include "gazebo_sim.hpp"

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
    node.Subscribe<gz::msgs::Image>("/world/pure_nav_rmul_2026/model/" + config.model
        + "/link/front_industrial_camera/sensor/front_industrial_camera/image",
        [&](const gz::msgs::Image& image) {
          if (image.width() == 1920 && image.height() == 1080 && !image.data().empty()){ ++images;
}
        });
    simulation::GazeboSim robot(config);
    robot.init();
    robot.start();
    const auto deadline = std::chrono::steady_clock::now()
                        + std::chrono::seconds(45);
    while (std::chrono::steady_clock::now() < deadline) {
      robot.step();
      if (scans >= 3 && imus >= 3 && images >= 3 && returns > 100) {
        core::DataHeader header{1000000000, 1, 1, core::Frame::kMap};
        const auto cloud = robot.lidar(header);
        if (!cloud.complete || cloud.points.size() < 10000) {
          continue;
        }
        std::cout << "native_map_points=" << cloud.points.size() << " ";
        std::cout << "GPU MID360 scans=" << scans
                  << " valid_returns=" << returns << " IMU=" << imus
                  << " camera_frames=" << images << '\n';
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
