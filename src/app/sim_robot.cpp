#include <cmath>
#include <csignal>
#include <fstream>
#include <iostream>
#include <thread>

#include "app_common/app_options.hpp"
#include "app_common/simulation_config.hpp"
#include "simulation/backends/gazebo_sim/gazebo_sim.hpp"

namespace {
  using namespace pure;
  struct Options {
    simulation::SimulationConfig config;
    std::filesystem::path output;
    core::Vec3d linear = core::Vec3d::Zero(), angular = core::Vec3d::Zero();
    double yaw = 0, pitch = 0, duration = 5;
    bool fast = false, help = false, check = false;
  };
  Options loadOptions(int argc, char** argv);
  void run(simulation::GazeboSim& robot, const Options& options);
}  // namespace

int main(int argc, char** argv) {
  using namespace pure;
  try {
    auto options = loadOptions(argc, argv);
    if (options.help) {
      return 0;
    }
    if (options.check) {
      std::cout << "simulation robot config valid\n";
      return 0;
    }
    app::configureAppLogging("sim_robot");
    const auto& settings = options.config;
    PN_LOG_DEBUG("sim","velocity=",options.linear.transpose()," duration_s=", options.duration);
    auto product = simulation::makeFactory(settings)->createTypedProduct();
    auto* robot = dynamic_cast<simulation::GazeboSim*>(product.get());
    if (!robot) {
      throw std::invalid_argument("robot controller requires Gazebo Sim");
    }
    app::installStopHandlers();
    robot->init();
    robot->start();
    PN_LOG_INFO("sim","backend=", settings.backend, " started (model=",settings.model,", world=",settings.world.string(),")");
    run(*robot, options);
    // Brake with the velocity loop before releasing the physical world.
    robot->setVelocity(core::Vec3d::Zero(), core::Vec3d::Zero());
    for (int i = 0; i < 1000; ++i) {
      robot->step();
    }
    const auto feedback = robot->controlState();
    PN_LOG_INFO("sim", "controlled_link=",feedback.chassis_link, " canonical_link=",feedback.canonical_link,
                " gimbal_yaw=",feedback.gimbal_yaw_rad," gimbal_pitch=",feedback.gimbal_pitch_rad);
    robot->stop();
    return 0;
  } catch (const std::exception& e) {
    PN_LOG_ERROR("sim", "simulation robot: ", e.what());
    return 1;
  }
}

namespace {
  Options loadOptions(int argc, char** argv) {
    const auto args = app::parseAppArguments(argc, argv, simulation::defaultConfigPath(),
        "pure_nav_sim_robot [--config FILE] [--vx MPS] [--vy MPS] "
        "[--yaw-rate RPS] [--gimbal-yaw RAD] [--gimbal-pitch RAD] "
        "[--duration SECONDS] [--output CSV] [--fast] [--render-sensors] [--check-config]",
        {"--output", "--vx", "--vy", "--yaw-rate", "--gimbal-yaw", "--gimbal-pitch", "--duration"},
        {"--fast", "--render-sensors"});
    Options options;
    options.help = args.help;
    options.check = args.check;
    if (args.help) {
      return options;
    }
    options.config = app::loadSimulationSettings(args.path).scene;
    for (const auto& [arg, value] : args.overrides) {
      if (arg == "--fast") {
        options.fast = true;
      } else if (arg == "--render-sensors") {
        options.config.render_sensors = true;
      } else if (arg == "--output") {
        options.output = value;
      } else if (arg == "--vx") {
        options.linear.x() = std::stod(value);
      } else if (arg == "--vy") {
        options.linear.y() = std::stod(value);
      } else if (arg == "--yaw-rate") {
        options.angular.z() = std::stod(value);
      } else if (arg == "--gimbal-yaw") {
        options.yaw = std::stod(value);
      } else if (arg == "--gimbal-pitch") {
        options.pitch = std::stod(value);
      } else if (arg == "--duration") {
        options.duration = std::stod(value);
      }
    }
    if (!std::isfinite(options.duration) || options.duration <= 0 || options.duration > 300) {
      throw std::invalid_argument("duration must be in (0, 300]");
    }
    return options;
  }

  void run(simulation::GazeboSim& robot, const Options& options) {
    for (int i = 0; i < 1000; ++i) {
      robot.step();
    }
    robot.setVelocity(options.linear, options.angular);
    robot.setGimbal(options.yaw, options.pitch);
    std::ofstream file;
    if (!options.output.empty()) {
      file.open(options.output);
      if (!file) {
        throw std::runtime_error("cannot open control trace");
      }
    }
    std::ostream& trace = options.output.empty() ? std::cout : file;
    trace << "time_s,x,y,z,chassis_yaw,gimbal_yaw,gimbal_pitch,vx,vy,wz,force_"
             "x,force_y,torque_z\n";
    const auto started = std::chrono::steady_clock::now();
    const auto ticks = static_cast<std::size_t>(options.duration * robot.getFreq());
    for (std::size_t i = 0; i < ticks && !app::stopping; ++i) {
      const auto state = robot.step();
      if (i % 20 == 0) {
        const auto q = state.pose.orientation.toRotationMatrix();
        const auto control = robot.controlState();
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
      if (!options.fast) {
        std::this_thread::sleep_until(
            started
            + std::chrono::duration<double>((i + 1) / robot.getFreq()));
      }
    }
  }
}  // namespace
