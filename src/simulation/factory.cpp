#include <cmath>

#include "backends/gazebo_classic/gazebo_classic.hpp"
#include "backends/gazebo_sim/gazebo_sim.hpp"
#include "backends/ignition/ignition_gazebo.hpp"
#include "backends/mujoco/mujoco.hpp"
#include "config/yaml.hpp"
#include "simulation.hpp"

namespace pure::simulation {
  std::filesystem::path defaultConfigPath() {
    return PURE_NAV_SIMULATION_CONFIG;
  }

  void validateConfig(const GazeboClassicConfig& config) {
    if (config.backend != "gazebo_classic" && config.backend != "gazebosim"
        && config.backend != "ignition" && config.backend != "mujoco") {
      throw std::invalid_argument("unsupported simulation backend");
    }
    if ((config.backend == "gazebosim" || config.backend == "ignition")
        && config.chassis_link.empty()) {
      throw std::invalid_argument(
          "Gazebo Sim / Ignition requires an explicit chassis link");
    }
    if ((config.backend == "ignition" || config.backend == "mujoco")
        && config.render_sensors) {
      throw std::invalid_argument(
          "Ignition / MuJoCo backend does not expose rendering sensors");
    }
    if (config.world.empty()
        || !std::filesystem::is_regular_file(config.world)) {
      throw std::invalid_argument("simulation world unavailable: "
                                  + config.world.string());
    }
    if (config.model.empty()) {
      throw std::invalid_argument("simulation model must not be empty");
    }
    if (!std::isfinite(config.base_height_m) || config.base_height_m < 0
        || config.base_height_m > 2) {
      throw std::invalid_argument("base_height_m must be in [0, 2]");
    }
    if (!std::isfinite(config.step_size_s) || config.step_size_s < 1e-6
        || config.step_size_s > 0.1) {
      throw std::invalid_argument("step_size_s must be in [1e-6, 0.1]");
    }
    if (!std::isfinite(config.max_yaw_rate_rps)
        || config.max_yaw_rate_rps <= 0.0 || config.max_yaw_rate_rps > 30.0) {
      throw std::invalid_argument("max_yaw_rate_rps must be in (0, 30]");
    }
  }

  GazeboClassicConfig loadConfig(const std::filesystem::path& path) {
    namespace cfg = common::config;
    const auto root = cfg::load(path);
    cfg::keys(root,
              {"version", "backend", "world", "model", "step_size_s",
               "base_height_m", "lidar_link", "chassis_link", "render_sensors",
               "navigation_envelope", "max_yaw_rate_rps"},
              "simulation");
    cfg::version(root);
    const auto backend = cfg::value<std::string>(root, "backend");
    if (backend != "gazebo_classic" && backend != "gazebosim"
        && backend != "ignition" && backend != "mujoco") {
      throw std::invalid_argument("unsupported simulation backend");
    }
    GazeboClassicConfig config;
    config.backend = backend;
    config.world = cfg::resolve(path, cfg::value<std::string>(root, "world"));
    config.model = cfg::value<std::string>(root, "model");
    config.step_size_s = cfg::number(root, "step_size_s");
    if (const auto envelope = root["navigation_envelope"]) {
      cfg::keys(envelope, {"length_m", "width_m", "height_m"},
                "navigation_envelope");
      config.length_m = cfg::number(envelope, "length_m");
      config.width_m = cfg::number(envelope, "width_m");
      config.height_m = cfg::number(envelope, "height_m");
    }
    if (root["base_height_m"]) {
      config.base_height_m = cfg::number(root, "base_height_m", true);
    }
    if (root["lidar_link"]) {
      config.lidar_link = cfg::value<std::string>(root, "lidar_link");
    }
    if (root["chassis_link"]) {
      config.chassis_link = cfg::value<std::string>(root, "chassis_link");
    }
    if (root["render_sensors"]) {
      config.render_sensors = cfg::value<bool>(root, "render_sensors");
    }
    if (root["max_yaw_rate_rps"]) {
      config.max_yaw_rate_rps = cfg::number(root, "max_yaw_rate_rps");
    }
    validateConfig(config);
    return config;
  }

  std::unique_ptr<core::ISimulationFactory> makeFactory(
      const std::filesystem::path& path) {
    return makeFactory(loadConfig(path));
  }
  std::unique_ptr<core::ISimulationFactory> makeFactory(
      const SimulationConfig& config) {
    validateConfig(config);
#ifdef PURE_NAV_HAS_IGNITION_GAZEBO
    if (config.backend == "ignition") {
      return std::make_unique<IgnitionGazeboFactory>(
          [config] { return std::make_unique<IgnitionGazebo>(config); });
    }
#endif
#ifdef PURE_NAV_HAS_GAZEBO_SIM
    if (config.backend == "gazebosim") {
      return std::make_unique<GazeboSimFactory>(
          [config] { return std::make_unique<GazeboSim>(config); });
    }
#endif
#ifdef PURE_NAV_HAS_GAZEBO_CLASSIC
    if (config.backend == "gazebo_classic") {
      return std::make_unique<GazeboClassicFactory>(
          [config] { return std::make_unique<GazeboClassic>(config); });
    }
#endif
#ifdef PURE_NAV_HAS_MUJOCO
    if (config.backend == "mujoco") {
      return std::make_unique<MujocoFactory>(
          [config] { return std::make_unique<MujocoSim>(config); });
    }
#endif
    throw std::runtime_error("simulation backend unavailable: " + config.backend
                             + "; install its SDK and reconfigure CMake");
  }
}  // namespace pure::simulation
