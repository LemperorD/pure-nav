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

  namespace {
    ScenarioMotion parseScenarioMotion(const std::string& value) {
      if (value == "stationary") {
        return ScenarioMotion::kStationary;
      }
      if (value == "linear_ping_pong") {
        return ScenarioMotion::kLinearPingPong;
      }
      if (value == "sinusoidal_crossing") {
        return ScenarioMotion::kSinusoidalCrossing;
      }
      if (value == "random_patrol") {
        return ScenarioMotion::kRandomPatrol;
      }
      if (value == "circular") {
        return ScenarioMotion::kCircular;
      }
      if (value == "stop_and_go") {
        return ScenarioMotion::kStopAndGo;
      }
      throw std::invalid_argument("unknown scenario motion: " + value);
    }
    Eigen::Vector3d readVec3(const YAML::Node& node, const char* name,
                             const Eigen::Vector3d& fallback) {
      if (!node[name]) {
        return fallback;
      }
      const auto value = node[name];
      if (!value.IsSequence() || value.size() != 3) {
        throw std::invalid_argument(std::string(name)
                                    + " must be a 3-element sequence");
      }
      return {value[0].as<double>(), value[1].as<double>(),
              value[2].as<double>()};
    }
    double readSignedNumber(const YAML::Node& node, const char* name,
                            double fallback) {
      if (!node[name]) {
        return fallback;
      }
      const double value = node[name].as<double>();
      if (!std::isfinite(value)) {
        throw std::invalid_argument(std::string(name) + " must be finite");
      }
      return value;
    }
    RotorMode parseRotorMode(const std::string& value) {
      if (value == "outpost") {
        return RotorMode::kOutpost;
      }
      if (value == "rune_small" || value == "small") {
        return RotorMode::kRuneSmall;
      }
      if (value == "rune_large" || value == "large") {
        return RotorMode::kRuneLarge;
      }
      throw std::invalid_argument("unknown rotor mode: " + value);
    }
  }  // namespace

  void validateConfig(const GazeboClassicConfig& config) {
    validateScenarioConfig(config.scenario);
    for (const auto& rotor : config.rotors) {
      validateRotorSpec(rotor);
    }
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
    if (config.lidar_scan_pattern != "non_repetitive"
        && config.lidar_scan_pattern != "repetitive") {
      throw std::invalid_argument(
          "lidar_scan_pattern must be non_repetitive or repetitive");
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
               "navigation_envelope", "max_yaw_rate_rps", "scenario", "rotors",
               "lidar_mount", "lidar_scan_pattern", "vehicle_frames"},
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
    if (root["lidar_mount"]) {
      config.lidar_mount = cfg::value<std::string>(root, "lidar_mount");
      if (config.lidar_mount != "chassis" && config.lidar_mount != "gimbal") {
        throw std::invalid_argument(
            "simulation.lidar_mount must be chassis or gimbal");
      }
    }
    if (root["lidar_scan_pattern"]) {
      config.lidar_scan_pattern = cfg::value<std::string>(root,
                                                          "lidar_scan_pattern");
    }
    if (root["vehicle_frames"]) {
      config.vehicle_frames = cfg::resolve(
          path, cfg::value<std::string>(root, "vehicle_frames"));
      if (config.vehicle_frames.empty()
          || !std::filesystem::is_regular_file(config.vehicle_frames)) {
        throw std::invalid_argument(
            "simulation.vehicle_frames must exist and be a file");
      }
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
    if (const auto scenario = root["scenario"]) {
      cfg::keys(scenario, {"enabled", "actors"}, "simulation.scenario");
      config.scenario.enabled = scenario["enabled"].as<bool>(false);
      if (const auto actors = scenario["actors"]) {
        if (!actors.IsSequence()) {
          throw std::invalid_argument(
              "simulation.scenario.actors must be a sequence");
        }
        for (const auto& node : actors) {
          cfg::keys(
              node,
              {"model", "chassis_link", "motion", "center_m", "amplitude_m",
               "angular_frequency_radps", "phase_rad", "max_speed_mps",
               "heading_rad", "linear_speed_mps", "stop_duration_s"},
              "simulation.scenario.actors[]");
          ScenarioActorConfig actor;
          actor.model_name = node["model"].as<std::string>(actor.model_name);
          actor.chassis_link = node["chassis_link"].as<std::string>(
              actor.chassis_link);
          actor.motion = parseScenarioMotion(
              node["motion"].as<std::string>("stationary"));
          actor.center_m = readVec3(node, "center_m", actor.center_m);
          actor.amplitude_m = node["amplitude_m"].as<double>(actor.amplitude_m);
          actor.angular_frequency_radps =
              node["angular_frequency_radps"].as<double>(
                  actor.angular_frequency_radps);
          actor.phase_rad = node["phase_rad"].as<double>(actor.phase_rad);
          actor.max_speed_mps = node["max_speed_mps"].as<double>(
              actor.max_speed_mps);
          actor.heading_rad = node["heading_rad"].as<double>(actor.heading_rad);
          actor.linear_speed_mps = node["linear_speed_mps"].as<double>(
              actor.linear_speed_mps);
          actor.stop_duration_s = node["stop_duration_s"].as<double>(
              actor.stop_duration_s);
          config.scenario.actors.push_back(std::move(actor));
        }
      }
    }
    if (const auto rotors = root["rotors"]) {
      if (!rotors.IsSequence()) {
        throw std::invalid_argument("simulation.rotors must be a sequence");
      }
      for (const auto& node : rotors) {
        cfg::keys(node,
                  {"mode", "model_name", "joint_name", "initial_angle_rad",
                   "initial_phase_rad", "direction", "constant_speed_radps",
                   "angular_speed_radps", "amplitude_radps", "frequency_radps",
                   "phase_rad"},
                  "simulation.rotors[]");
        RotorSpec rotor;
        rotor.mode = parseRotorMode(cfg::value<std::string>(node, "mode"));
        rotor.model_name = cfg::value<std::string>(node, "model_name");
        if (node["joint_name"]) {
          rotor.joint_name = cfg::value<std::string>(node, "joint_name");
        }
        if (node["initial_angle_rad"]) {
          rotor.initial_angle_rad = readSignedNumber(node, "initial_angle_rad",
                                                     rotor.initial_angle_rad);
        } else if (node["initial_phase_rad"]) {
          rotor.initial_angle_rad = readSignedNumber(node, "initial_phase_rad",
                                                     rotor.initial_angle_rad);
        }
        rotor.direction = readSignedNumber(node, "direction", rotor.direction);
        if (node["constant_speed_radps"]) {
          rotor.constant_speed_radps = readSignedNumber(
              node, "constant_speed_radps", rotor.constant_speed_radps);
        } else if (node["angular_speed_radps"]) {
          rotor.constant_speed_radps = readSignedNumber(
              node, "angular_speed_radps", rotor.constant_speed_radps);
        }
        rotor.amplitude_radps = readSignedNumber(node, "amplitude_radps",
                                                 rotor.amplitude_radps);
        rotor.frequency_radps = readSignedNumber(node, "frequency_radps",
                                                 rotor.frequency_radps);
        rotor.phase_rad = readSignedNumber(node, "phase_rad", rotor.phase_rad);
        if (rotor.mode == RotorMode::kOutpost
            && rotor.constant_speed_radps == 0.0) {
          rotor.constant_speed_radps = 0.8 * std::acos(-1.0);
        } else if (rotor.mode == RotorMode::kRuneSmall
                   && rotor.constant_speed_radps == 0.0) {
          rotor.constant_speed_radps = std::acos(-1.0) / 3.0;
        } else if (rotor.mode == RotorMode::kRuneLarge) {
          if (rotor.amplitude_radps == 0.0) {
            rotor.amplitude_radps = 0.9;
          }
          if (rotor.frequency_radps == 0.0) {
            rotor.frequency_radps = 1.9;
          }
        }
        validateRotorSpec(rotor);
        config.rotors.push_back(std::move(rotor));
      }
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
