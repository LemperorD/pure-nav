#include "sim_navigation_options.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>

#include "config/yaml.hpp"
#include "simulation_config.hpp"

namespace pure::app {
  namespace {
    void printUsage(const std::filesystem::path& default_config) {
      std::cout
          << "Usage: pure_nav_sim_navigation [--config simulation.yaml] "
             "[--snapshot FILE] [--autoaim-config FILE] [--autoaim-snapshot "
             "FILE] "
             "[--planner "
             "grid_esdf_ego|grid_esdf_minco|grid_esdf_minco_opt|"
             "grid_esdf_neupan|grid_esdf_mppi|pct|astar|astar_bspline|jps|"
             "jps_bspline] "
             "[--controller mpc|omni_pid] [--spin-rate RAD_PER_SEC] "
             "[--spin-schedule SPEC] [--max-yaw-rate RAD_PER_SEC] "
             "[--goal X Y] [--duration SECONDS] "
             "[--tracker-input full|nonstatic] "
             "[--dynamic-obstacles cluster_tracker|m_detector|hybrid] "
             "[--dynamic-m-detector] [--dynamic-hybrid] [--log-dir DIR] "
             "[--fast] [--trace] [--render-sensors] [--require-arrival] "
             "[--trace-poses] [--profile] [--check-config] "
             "[--record DIR] [--record-stationary-stop SECONDS] "
             "[--record-start-motion SECONDS] "
             "[--record-event-hold SECONDS] "
             "[--capture DIR] [--capture-label NAME] [--capture-warmup S] "
             "[--ego-pattern none|spin|translate_spin] [--ego-speed MPS] "
             "[--dynamic-config FILE]\n"
          << "Default config: " << default_config.string() << '\n';
    }

    void applyRuntimeYaml(const YAML::Node& runtime,
                          const std::filesystem::path& config_path,
                          SimNavigationOptions& o) {
      if (!runtime || runtime.IsNull()) {
        return;
      }
      if (!runtime.IsMap()) {
        throw std::invalid_argument("simulation runtime section must be a map");
      }
      namespace cfg = common::config;
      if (runtime["planner"]) {
        o.planner_name = runtime["planner"].as<std::string>();
      }
      if (runtime["controller"]) {
        o.controller_name = runtime["controller"].as<std::string>();
      }
      if (runtime["localization"]) {
        o.localization_mode = runtime["localization"].as<std::string>();
      }
      if (runtime["dynamic_obstacles"]) {
        o.dynamic_mode = runtime["dynamic_obstacles"].as<std::string>();
      }
      if (runtime["dynamic_config"]) {
        o.dynamic_config_path = cfg::resolve(
                                    config_path,
                                    runtime["dynamic_config"].as<std::string>())
                                    .string();
      }
      if (runtime["snapshot"]) {
        o.snapshot = cfg::resolve(config_path,
                                  runtime["snapshot"].as<std::string>());
      }
      if (runtime["log_dir"]) {
        o.log_dir = cfg::resolve(config_path,
                                 runtime["log_dir"].as<std::string>());
      }
      if (runtime["duration_s"]) {
        o.duration = runtime["duration_s"].as<double>();
      }
      if (runtime["render_sensors"]) {
        o.render_sensors = runtime["render_sensors"].as<bool>();
      }
      if (runtime["goal"] && runtime["goal"].IsSequence()
          && runtime["goal"].size() >= 2) {
        o.target.x() = runtime["goal"][0].as<double>();
        o.target.y() = runtime["goal"][1].as<double>();
        o.has_goal = true;
      }
    }
  }  // namespace

  perception::MotionSegmentationMode parseDynamicMode(const std::string& mode) {
    if (mode == "cluster_tracker" || mode == "none") {
      return perception::MotionSegmentationMode::kNone;
    }
    if (mode == "m_detector") {
      return perception::MotionSegmentationMode::kMDetector;
    }
    if (mode == "hybrid") {
      return perception::MotionSegmentationMode::kHybrid;
    }
    throw std::invalid_argument(
        "dynamic_obstacles must be cluster_tracker, m_detector or hybrid");
  }

  SimNavigationOptions loadSimNavigationOptions(
      int argc, char** argv, const std::filesystem::path& default_config,
      const std::filesystem::path& default_snapshot) {
    SimNavigationOptions o;
    o.config_path = default_config;
    o.snapshot = default_snapshot;

    // 第一遍先定位 --help 与 --config，优先从 YAML 加载完备参数体系。
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--help") {
        printUsage(default_config);
        o.help = true;
        return o;
      }
      if (arg == "--config" && i + 1 < argc) {
        o.config_path = argv[++i];
      }
    }

    auto settings = loadSimulationSettings(o.config_path);
    o.sim_config = std::move(settings.scene);
    applyRuntimeYaml(settings.runtime, o.config_path, o);

    // 第二遍叠加可选命令行覆盖，完全兼容既有脚本与自动化测试。
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--camera-smoke") {
        o.camera_smoke = true;
        continue;
      }
      if (arg == "--settle-steps") {
        if (++i == argc) {
          throw std::invalid_argument("--settle-steps requires a value");
        }
        o.settle_steps = std::stoi(argv[i]);
        continue;
      }
      if (arg == "--render-sensors") {
        o.render_sensors = true;
        continue;
      }
      if (arg == "--trace") {
        o.trace = true;
        continue;
      }
      if (arg == "--trace-poses") {
        o.trace_poses = true;
        continue;
      }
      if (arg == "--profile") {
        o.profile = true;
        continue;
      }
      if (arg == "--fast") {
        o.fast = true;
        continue;
      }
      if (arg == "--check-config") {
        o.check = true;
        continue;
      }
      if (arg == "--require-arrival") {
        o.require_arrival = true;
        continue;
      }
      if (arg == "--dynamic-m-detector") {
        o.dynamic_mode = "m_detector";
        continue;
      }
      if (arg == "--dynamic-hybrid") {
        o.dynamic_mode = "hybrid";
        continue;
      }
      if (arg == "--drive-from-mcu") {
        o.drive_from_mcu = true;
        continue;
      }
      if (++i == argc) {
        throw std::invalid_argument("missing argument: " + arg);
      }
      if (arg == "--config") {
        o.config_path = argv[i];
      } else if (arg == "--snapshot") {
        o.snapshot = argv[i];
      } else if (arg == "--log-dir") {
        o.log_dir = argv[i];
      } else if (arg == "--autoaim-config") {
        o.autoaim_config = argv[i];
      } else if (arg == "--autoaim-snapshot") {
        o.autoaim_snapshot = argv[i];
      } else if (arg == "--autoaim-log") {
        o.autoaim_log = argv[i];
      } else if (arg == "--planner") {
        o.planner_name = argv[i];
      } else if (arg == "--controller") {
        o.controller_name = argv[i];
      } else if (arg == "--dynamic-obstacles") {
        o.dynamic_mode = argv[i];
      } else if (arg == "--tracker-input") {
        o.tracker_input = argv[i];
        if (o.tracker_input != "full" && o.tracker_input != "nonstatic") {
          throw std::invalid_argument(
              "--tracker-input must be full or nonstatic");
        }
      } else if (arg == "--spin-rate") {
        std::size_t parsed = 0;
        o.motion = {core::ChassisMotionMode::kSpin,
                    std::stod(argv[i], &parsed)};
        if (argv[i][parsed] != '\0' || !o.motion.valid()) {
          throw std::invalid_argument(
              "--spin-rate requires a finite nonzero value in rad/s");
        }
      } else if (arg == "--spin-schedule") {
        o.spin_schedule_spec = argv[i];
      } else if (arg == "--max-yaw-rate") {
        std::size_t parsed = 0;
        const double rate = std::stod(argv[i], &parsed);
        if (argv[i][parsed] != '\0' || !std::isfinite(rate) || rate <= 0.0
            || rate > 30.0) {
          throw std::invalid_argument(
              "--max-yaw-rate requires a finite value in (0, 30] rad/s");
        }
        o.max_yaw_rate_override = rate;
      } else if (arg == "--duration") {
        o.duration = std::stod(argv[i]);
      } else if (arg == "--goal") {
        o.target.x() = std::stod(argv[i]);
        if (++i == argc) {
          throw std::invalid_argument("goal requires X Y");
        }
        o.target.y() = std::stod(argv[i]);
        o.has_goal = true;
      } else if (arg == "--record") {
        o.record_options.directory = argv[i];
      } else if (arg == "--record-stationary-stop") {
        o.record_options.stationary_stop_s = std::stod(argv[i]);
      } else if (arg == "--record-start-motion") {
        o.record_options.start_motion_s = std::stod(argv[i]);
      } else if (arg == "--record-event-hold") {
        o.record_options.event_hold_s = std::stod(argv[i]);
      } else if (arg == "--capture") {
        o.capture_directory = argv[i];
      } else if (arg == "--capture-label") {
        o.capture_label = argv[i];
      } else if (arg == "--capture-warmup") {
        o.capture_warmup_s = std::stod(argv[i]);
      } else if (arg == "--ego-pattern") {
        o.ego_pattern = argv[i];
      } else if (arg == "--ego-speed") {
        o.ego_speed = std::stod(argv[i]);
      } else if (arg == "--ego-radius") {
        o.ego_radius_m = std::stod(argv[i]);
      } else if (arg == "--dynamic-config") {
        o.dynamic_config_path = argv[i];
      } else if (arg == "--localization") {
        o.localization_mode = argv[i];
      } else if (arg == "--mcu-profile") {
        o.mcu_profile = argv[i];
      } else if (arg == "--mcu-delay-ms") {
        o.mcu_delay_ms = std::stod(argv[i]);
      } else if (arg == "--mcu-jitter-ms") {
        o.mcu_jitter_ms = std::stod(argv[i]);
      } else if (arg == "--mcu-drop-rate") {
        o.mcu_drop_rate = std::stod(argv[i]);
      } else if (arg == "--mcu-reorder-rate") {
        o.mcu_reorder_rate = std::stod(argv[i]);
      } else if (arg == "--mcu-zero-bias-deg") {
        o.mcu_zero_bias_deg = std::stod(argv[i]);
      } else if (arg == "--mcu-disconnect-at-s") {
        o.mcu_disconnect_at_s = std::stod(argv[i]);
      } else if (arg == "--mcu-uncertainty-ms") {
        o.mcu_uncertainty_ms = std::stod(argv[i]);
      } else if (arg == "--mount-log") {
        o.mount_log_path = argv[i];
      } else if (arg == "--mount-switch-at-s") {
        o.mount_switch_at_s = std::stod(argv[i]);
      } else if (arg == "--ego-stop-at-s") {
        o.ego_stop_at_s = std::stod(argv[i]);
      } else if (arg == "--lio-scan-period-ms") {
        o.lio_scan_period_ms = std::stod(argv[i]);
      } else if (arg == "--lio-point-stride") {
        o.lio_point_stride = std::stoi(argv[i]);
      } else if (arg == "--lio-imu-history-ms") {
        o.lio_imu_history_ms = std::stod(argv[i]);
      } else if (arg == "--scan-time-bias-ms") {
        o.scan_time_bias_ms = std::stod(argv[i]);
      } else if (arg == "--gimbal-mode") {
        o.gimbal_mode = argv[i];
      } else if (arg == "--gimbal-sweep-amplitude") {
        o.gimbal_sweep_amplitude_rad = std::stod(argv[i]);
      } else if (arg == "--gimbal-sweep-frequency-hz") {
        o.gimbal_sweep_frequency_hz = std::stod(argv[i]);
      } else if (arg == "--lidar-noise-m") {
        o.lidar_noise_m = std::stod(argv[i]);
      } else if (arg == "--seed") {
        o.seed = std::stoull(argv[i]);
      } else {
        throw std::invalid_argument("unknown option: " + arg);
      }
    }

    (void)parseDynamicMode(o.dynamic_mode);
    if (o.settle_steps < 0 || o.settle_steps > 100000) {
      throw std::invalid_argument("settle-steps must be in [0, 100000]");
    }
    if (!o.target.allFinite() || !std::isfinite(o.duration) || o.duration < 0
        || o.duration > 86400
        || (o.require_arrival && (!o.has_goal || o.duration <= 0))
        || (o.fast && o.duration <= 0) || o.snapshot.empty()) {
      throw std::invalid_argument(
          "invalid goal/duration; fast requires bounded duration; "
          "require-arrival requires goal");
    }
    if (!o.autoaim_snapshot.empty() && o.autoaim_config.empty()) {
      throw std::invalid_argument("autoaim-snapshot requires autoaim-config");
    }
    if (o.ego_pattern != "none" && o.ego_pattern != "spin"
        && o.ego_pattern != "translate_spin" && o.ego_pattern != "straight"
        && o.ego_pattern != "circle") {
      throw std::invalid_argument(
          "--ego-pattern must be none, spin, translate_spin, straight or "
          "circle");
    }
    if (!std::isfinite(o.ego_speed) || o.ego_speed < 0
        || !std::isfinite(o.capture_warmup_s) || o.capture_warmup_s < 0) {
      throw std::invalid_argument("invalid ego speed or capture warmup");
    }
    if (!std::isfinite(o.ego_radius_m) || o.ego_radius_m <= 0.0) {
      throw std::invalid_argument("--ego-radius must be positive finite");
    }
    if (o.localization_mode != "truth" && o.localization_mode != "imu_fixture"
        && o.localization_mode != "lio") {
      throw std::invalid_argument(
          "--localization must be truth, imu_fixture or lio");
    }
    if (o.mcu_profile != "si_contract"
        && o.mcu_profile != "firmware_snapshot") {
      throw std::invalid_argument(
          "--mcu-profile must be si_contract or firmware_snapshot");
    }
    if (o.gimbal_mode != "hold" && o.gimbal_mode != "sweep"
        && o.gimbal_mode != "fixed" && o.gimbal_mode != "duck") {
      throw std::invalid_argument(
          "--gimbal-mode must be hold, sweep, duck or fixed");
    }
    for (const double value :
         {o.mcu_delay_ms, o.mcu_jitter_ms, o.mcu_drop_rate, o.mcu_reorder_rate,
          o.mcu_zero_bias_deg, o.mcu_uncertainty_ms, o.lio_scan_period_ms,
          o.lio_imu_history_ms, o.scan_time_bias_ms,
          o.gimbal_sweep_amplitude_rad, o.gimbal_sweep_frequency_hz,
          o.lidar_noise_m}) {
      if (!std::isfinite(value)) {
        throw std::invalid_argument("non-finite numeric option");
      }
    }
    if (o.mcu_delay_ms < 0 || o.mcu_jitter_ms < 0 || o.mcu_drop_rate < 0
        || o.mcu_drop_rate > 1 || o.mcu_reorder_rate < 0
        || o.mcu_reorder_rate > 1 || o.mcu_uncertainty_ms < 0
        || o.lio_scan_period_ms <= 0 || o.lio_imu_history_ms <= 0
        || o.lio_point_stride <= 0 || o.lidar_noise_m < 0
        || o.scan_time_bias_ms < 0
        || o.scan_time_bias_ms >= o.lio_scan_period_ms) {
      throw std::invalid_argument("invalid fault injection parameters");
    }
    if (o.mcu_disconnect_at_s < -1 || o.mount_switch_at_s < -1
        || o.ego_stop_at_s < -1) {
      throw std::invalid_argument("invalid timed option");
    }
    if (o.localization_mode != "truth" && o.ego_pattern == "none") {
      o.ego_pattern = "straight";
      o.ego_speed = 0.0;
    }
    common::recording::validateOptions(o.record_options);
    o.motion_schedule = simulation::MotionSchedule::parse(o.spin_schedule_spec);
    if (!o.autoaim_config.empty() && o.autoaim_snapshot.empty()) {
      o.autoaim_snapshot = o.snapshot.parent_path() / "autoaim.json";
    }
    return o;
  }
}  // namespace pure::app
