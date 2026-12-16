#include <cmath>
#include <csignal>
#include <fstream>
#include <iostream>
#include <thread>

#include "simulation/backends/gazebo_sim/gazebo_sim.hpp"

namespace {
  volatile std::sig_atomic_t stopping = 0;
  void onSignal(int) {
    stopping = 1;
  }
}  // namespace
int main(int argc, char** argv) {
  using namespace pure;
  try {
    auto config = simulation::defaultConfigPath();
    std::filesystem::path output;
    core::Vec3d linear = core::Vec3d::Zero(), angular = core::Vec3d::Zero();
    double yaw = 0, pitch = 0, duration = 5;
    bool fast = false, render_sensors = false;
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--help") {
        std::cout << "Usage: pure_nav_sim_robot [--config FILE] [--vx MPS] "
                     "[--vy MPS] "
                     "[--yaw-rate RPS] [--gimbal-yaw RAD] [--gimbal-pitch RAD] "
                     "[--duration SECONDS] [--output CSV] [--fast] "
                     "[--render-sensors]\n";
        return 0;
      }
      if (arg == "--render-sensors") {
        render_sensors = true;
        continue;
      }
      if (arg == "--fast") {
        fast = true;
        continue;
      }
      if (++i == argc) {
        throw std::invalid_argument("missing value: " + arg);
      }
      if (arg == "--config") {
        config = argv[i];
      } else if (arg == "--output") {
        output = argv[i];
      } else if (arg == "--vx") {
        linear.x() = std::stod(argv[i]);
      } else if (arg == "--vy") {
        linear.y() = std::stod(argv[i]);
      } else if (arg == "--yaw-rate") {
        angular.z() = std::stod(argv[i]);
      } else if (arg == "--gimbal-yaw") {
        yaw = std::stod(argv[i]);
      } else if (arg == "--gimbal-pitch") {
        pitch = std::stod(argv[i]);
      } else if (arg == "--duration") {
        duration = std::stod(argv[i]);
      } else {
        throw std::invalid_argument("unknown option: " + arg);
      }
    }
    if (!std::isfinite(duration) || duration <= 0 || duration > 300) {
      throw std::invalid_argument("duration must be in (0, 300]");
    }
    auto settings = simulation::loadConfig(config);
    settings.render_sensors = settings.render_sensors || render_sensors;
    auto product = simulation::makeFactory(settings)->createTypedProduct();
    auto* robot = dynamic_cast<simulation::GazeboSim*>(product.get());
    if (!robot) {
      throw std::invalid_argument("robot controller requires Gazebo Sim");
    }
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    robot->init();
    robot->start();
    for (int i = 0; i < 1000; ++i) {
      robot->step();
    }
    robot->setVelocity(linear, angular);
    robot->setGimbal(yaw, pitch);
    std::ofstream file;
    if (!output.empty()) {
      file.open(output);
      if (!file) {
        throw std::runtime_error("cannot open control trace");
      }
    }
    std::ostream& trace = output.empty() ? std::cout : file;
    trace << "time_s,x,y,z,chassis_yaw,gimbal_yaw,gimbal_pitch,vx,vy,wz,force_"
             "x,force_y,torque_z\n";
    const auto started = std::chrono::steady_clock::now();
    const auto ticks = static_cast<std::size_t>(duration * robot->getFreq());
    for (std::size_t i = 0; i < ticks && !stopping; ++i) {
      const auto state = robot->step();
      if (i % 20 == 0) {
        const auto q = state.pose.orientation.toRotationMatrix();
        const auto control = robot->controlState();
        trace << state.time_s << ',' << state.pose.position.x() << ','
              << state.pose.position.y() << ',' << state.pose.position.z()
              << ',' << std::atan2(q(1, 0), q(0, 0)) << ','
              << control.gimbal_yaw_rad << ',' << control.gimbal_pitch_rad
              << ',' << state.linear_velocity.x() << ','
              << state.linear_velocity.y() << ',' << state.angular_velocity.z()
              << ',' << control.chassis_force.x() << ','
              << control.chassis_force.y() << ',' << control.chassis_torque_nm
              << '\n';
      }
      if (!fast) {
        std::this_thread::sleep_until(
            started
            + std::chrono::duration<double>((i + 1) / robot->getFreq()));
      }
    }
    // Brake with the velocity loop before releasing the physical world.
    robot->setVelocity(core::Vec3d::Zero(), core::Vec3d::Zero());
    for (int i = 0; i < 1000; ++i) {
      robot->step();
    }
    const auto feedback = robot->controlState();
    std::cerr << "controlled_link=" << feedback.chassis_link
              << " canonical_link=" << feedback.canonical_link
              << " gimbal_yaw=" << feedback.gimbal_yaw_rad
              << " gimbal_pitch=" << feedback.gimbal_pitch_rad << '\n';
    robot->stop();
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "simulation robot: " << e.what() << '\n';
    return 1;
  }
}
