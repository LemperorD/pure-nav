#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

#include "debug_snapshot.hpp"
#ifdef PURE_NAV_SIM_AUTOAIM
#include "simulation/bridge/autoaim_simulation.hpp"
#endif
#include "nav_common/controller.hpp"
#include "nav_common/decision/goal_command.hpp"
#include "nav_common/planner.hpp"
#include "nav_common/runtime/navigation_recorder.hpp"
#include "nav_common/terrain_guard.hpp"
#include "perception/ROG-Map/rog_map.hpp"
#include "perception/terrain/dynamic_pipeline.hpp"
#include "simulation/backends/gazebo_classic/gazebo_classic.hpp"
#include "simulation/backends/gazebo_sim/gazebo_sim.hpp"
#include "simulation/backends/mujoco/mujoco.hpp"
#include "simulation/bridge/motion_schedule.hpp"
#include "simulation/bridge/navigation_frames.hpp"
#include "simulation/bridge/sentry_chassis_bridge.hpp"
#include "simulation/bridge/stuck_recovery.hpp"

namespace {
  volatile std::sig_atomic_t stopping = 0;
  void onSignal(int) {
    stopping = 1;
  }
  pure::core::Timestamp nowNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
  }
  std::int64_t wallMs() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::system_clock::now().time_since_epoch())
        .count();
  }

  template <class Callback>
  decltype(auto) timed(bool enabled,
                       std::map<std::string, std::vector<double>>& stages,
                       const char* name, Callback&& callback) {
    using Result = decltype(callback());
    if (!enabled) {
      return callback();
    }
    const auto start = std::chrono::steady_clock::now();
    if constexpr (std::is_void_v<Result>) {
      callback();
      stages[name].push_back(std::chrono::duration<double, std::milli>(
                                 std::chrono::steady_clock::now() - start)
                                 .count());
      return;
    } else {
      Result result = callback();
      stages[name].push_back(std::chrono::duration<double, std::milli>(
                                 std::chrono::steady_clock::now() - start)
                                 .count());
      return result;
    }
  }
  struct CaptureWriter {
    std::filesystem::path directory;
    std::ofstream frames;
    std::ofstream truth;
    std::size_t frame_index{0};

    bool open(const std::filesystem::path& dir, const std::string& label,
              const std::filesystem::path& config_path,
              const pure::simulation::SimulationConfig& config,
              double duration_s, const std::string& ego_pattern,
              double ego_speed, double warmup_s) {
      directory = dir;
      std::error_code ec;
      std::filesystem::create_directories(directory / "scans", ec);
      if (ec) {
        return false;
      }
      frames.open(directory / "frames.csv", std::ios::trunc);
      truth.open(directory / "truth.csv", std::ios::trunc);
      if (!frames || !truth) {
        return false;
      }
      frames << "index,stamp_ns,sequence,session,scan_sequence,scan_session,"
                "scan_header_stamp_ns,scan_end_ns,state_frame,scan_frame,"
                "loc_state,sim_time_s,sx,sy,sz,sqw,sqx,sqy,sqz,px,py,pz,"
                "pqw,pqx,pqy,pqz,vx,vy,vz,wx,wy,wz,robot_length,robot_width,"
                "robot_height,robot_margin,point_count,scan_file,"
                "gpu_source_sequence,gpu_source_time_s\n";
      truth << "frame_index,actor_id,model_name,stamp_ns,sim_time_s,x,y,z,"
               "qw,qx,qy,qz,vx,vy,vz,wx,wy,wz\n";
      frames.flush();
      truth.flush();
      const auto escape = [](const std::string& value) {
        std::string result;
        for (const char c : value) {
          if (c == '"' || c == '\\') {
            result += '\\';
          }
          result += c;
        }
        return result;
      };
      std::ofstream manifest(directory / "manifest.json", std::ios::trunc);
      manifest << "{\n"
               << "  \"label\": \"" << escape(label) << "\",\n"
               << "  \"config\": \"" << escape(config.world.string()) << "\",\n"
               << "  \"provenance_config\": \"" << escape(config.world.string())
               << "\",\n"
               << "  \"model\": \"" << escape(config.model) << "\",\n"
               << "  \"lidar_link\": \"" << escape(config.lidar_link) << "\",\n"
               << "  \"render_sensors\": "
               << (config.render_sensors ? "true" : "false") << ",\n"
               << "  \"step_size_s\": " << config.step_size_s << ",\n"
               << "  \"duration_s\": " << duration_s << ",\n"
               << "  \"warmup_s\": " << warmup_s << ",\n"
               << "  \"ego_pattern\": \"" << escape(ego_pattern) << "\",\n"
               << "  \"ego_translate_speed_mps\": " << ego_speed << ",\n"
               << "  \"scenario_enabled\": "
               << (config.scenario.enabled ? "true" : "false") << ",\n"
               << "  \"actors\": [";
      for (std::size_t i = 0; i < config.scenario.actors.size(); ++i) {
        if (i != 0) {
          manifest << ",";
        }
        manifest << "{\"model\": \""
                 << escape(config.scenario.actors[i].model_name) << "\"}";
      }
      manifest << "]\n}\n";
      return true;
    }

    void writeFrame(const pure::core::TerrainInput& input,
                    const pure::core::PointCloudMap& cloud,
                    const std::vector<pure::simulation::ActorTruth>& actors,
                    double sim_time_s,
                    const pure::simulation::LidarScanMeta& meta) {
      if (!frames || !truth) {
        return;
      }
      const auto& state = input.state;
      const auto& pose = state.pose;
      const auto& sensor = input.sensor_pose;
      const auto scan_name = "scans/"
                           + (std::ostringstream()
                              << std::setw(6) << std::setfill('0')
                              << frame_index << ".bin")
                                 .str();
      std::ofstream scan_file(directory / scan_name, std::ios::binary);
      if (!scan_file) {
        return;
      }
      const std::uint32_t count = static_cast<std::uint32_t>(
          cloud.points.size());
      scan_file.write(reinterpret_cast<const char*>(&count), sizeof(count));
      for (const auto& point : cloud.points) {
        const float values[4] = {point.position.x(), point.position.y(),
                                 point.position.z(), point.intensity};
        scan_file.write(reinterpret_cast<const char*>(values), sizeof(values));
      }
      scan_file.close();
      std::ostringstream row;
      row << std::fixed << std::setprecision(9);
      row << frame_index << ',' << state.header.stamp_ns << ','
          << state.header.sequence << ',' << state.header.session << ','
          << state.scan_sequence << ',' << state.scan_session << ','
          << cloud.header.stamp_ns << ',' << cloud.end_ns << ','
          << static_cast<int>(state.header.frame) << ','
          << static_cast<int>(cloud.header.frame) << ','
          << static_cast<int>(state.state) << ',' << sim_time_s << ','
          << sensor.position.x() << ',' << sensor.position.y() << ','
          << sensor.position.z() << ',' << sensor.orientation.w() << ','
          << sensor.orientation.x() << ',' << sensor.orientation.y() << ','
          << sensor.orientation.z() << ',' << pose.position.x() << ','
          << pose.position.y() << ',' << pose.position.z() << ','
          << pose.orientation.w() << ',' << pose.orientation.x() << ','
          << pose.orientation.y() << ',' << pose.orientation.z() << ','
          << state.linear_velocity.x() << ',' << state.linear_velocity.y()
          << ',' << state.linear_velocity.z() << ','
          << state.angular_velocity.x() << ',' << state.angular_velocity.y()
          << ',' << state.angular_velocity.z() << ',' << input.robot.length_m
          << ',' << input.robot.width_m << ',' << input.robot.height_m << ','
          << input.robot.safety_margin_m << ',' << count << ',' << scan_name
          << ',' << meta.source_sequence << ',' << meta.source_time_s << '\n';
      frames << row.str();
      frames.flush();
      for (const auto& actor : actors) {
        std::ostringstream trow;
        trow << std::fixed << std::setprecision(9);
        trow << frame_index << ',' << actor.actor_id << ',' << actor.model_name
             << ',' << actor.stamp_ns << ',' << actor.simulation_time_s << ','
             << actor.pose.position.x() << ',' << actor.pose.position.y() << ','
             << actor.pose.position.z() << ',' << actor.pose.orientation.w()
             << ',' << actor.pose.orientation.x() << ','
             << actor.pose.orientation.y() << ',' << actor.pose.orientation.z()
             << ',' << actor.linear_velocity.x() << ','
             << actor.linear_velocity.y() << ',' << actor.linear_velocity.z()
             << ',' << actor.angular_velocity.x() << ','
             << actor.angular_velocity.y() << ',' << actor.angular_velocity.z()
             << '\n';
        truth << trow.str();
      }
      truth.flush();
      ++frame_index;
    }

    void close() {
      frames.close();
      truth.close();
    }
  };

  template <class T>
  std::unique_ptr<T> create(const pure::core::INavigationFactory& factory) {
    auto product = factory.createTypedProduct();
    auto* typed = dynamic_cast<T*>(product.get());
    if (!typed) {
      throw std::logic_error("wrong navigation product");
    }
    product.release();
    std::unique_ptr<T> result(typed);
    result->init();
    return result;
  }
}  // namespace
int main(int argc, char** argv) {
  using namespace pure;
  try {
    std::filesystem::path config = PURE_NAV_SIM_NAVIGATION_CONFIG;
    std::filesystem::path snapshot = PURE_NAV_SIM_SNAPSHOT;
    std::filesystem::path autoaim_config, autoaim_snapshot, autoaim_log;
    common::recording::Options record_options;
    std::string planner_name = "grid_esdf_ego";
    std::string controller_name = "mpc";
    std::string tracker_input = "full";
    std::string spin_schedule_spec;
    std::string capture_directory, capture_label{"capture"};
    std::string ego_pattern{"none"};
    std::string dynamic_config_path;
    double ego_speed = 0.08;
    double capture_warmup_s = 0;
    bool dynamic_m_detector = false;
    std::optional<double> max_yaw_rate_override;
    core::ChassisMotion motion;
    double duration = 0;
    bool trace = false, trace_poses = false, render_sensors = false;
    bool camera_smoke = false;
    int settle_steps = 1000;
    bool fast = false, check = false, require_arrival = false, has_goal = false;
    bool profile = false;
    std::map<std::string, std::vector<double>> profile_stages;
    core::Vec3d target = core::Vec3d::Zero();
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--help") {
        std::cout
            << "Usage: pure_nav_sim_navigation [--config simulation.yaml] "
               "[--snapshot FILE] [--autoaim-config FILE] [--autoaim-snapshot "
               "FILE] "
               "[--planner "
               "grid_esdf_ego|grid_esdf_minco|grid_esdf_minco_opt|"
               "grid_esdf_neupan|grid_esdf_mppi|astar|astar_bspline|jps|"
               "jps_bspline] "
               "[--controller mpc|omni_pid] [--spin-rate RAD_PER_SEC] "
               "[--spin-schedule SPEC] [--max-yaw-rate RAD_PER_SEC] "
               "[--goal X Y] [--duration SECONDS] "
               "[--tracker-input full|nonstatic] "
               "[--fast] [--trace] [--render-sensors] [--require-arrival] "
               "[--trace-poses] [--profile] [--check-config] "
               "[--record DIR] [--record-stationary-stop SECONDS] "
               "[--record-start-motion SECONDS] "
               "[--record-event-hold SECONDS] "
               "[--capture DIR] [--capture-label NAME] [--capture-warmup S] "
               "[--ego-pattern none|spin|translate_spin] [--ego-speed MPS] "
               "[--dynamic-config FILE] [--dynamic-m-detector]\n";
        return 0;
      }
      if (arg == "--camera-smoke") {
        camera_smoke = true;
        continue;
      }
      if (arg == "--settle-steps") {
        if (++i == argc) {
          throw std::invalid_argument("--settle-steps requires a value");
        }
        settle_steps = std::stoi(argv[i]);
        continue;
      }
      if (arg == "--render-sensors") {
        render_sensors = true;
        continue;
      }
      if (arg == "--trace") {
        trace = true;
        continue;
      }
      if (arg == "--trace-poses") {
        trace_poses = true;
        continue;
      }
      if (arg == "--profile") {
        profile = true;
        continue;
      }
      if (arg == "--fast") {
        fast = true;
        continue;
      }
      if (arg == "--check-config") {
        check = true;
        continue;
      }
      if (arg == "--require-arrival") {
        require_arrival = true;
        continue;
      }
      if (arg == "--dynamic-m-detector") {
        dynamic_m_detector = true;
        continue;
      }
      if (++i == argc) {
        throw std::invalid_argument("missing argument: " + arg);
      }
      if (arg == "--config") {
        config = argv[i];
      } else if (arg == "--snapshot") {
        snapshot = argv[i];
      } else if (arg == "--autoaim-config") {
        autoaim_config = argv[i];
      } else if (arg == "--autoaim-snapshot") {
        autoaim_snapshot = argv[i];
      } else if (arg == "--autoaim-log") {
        autoaim_log = argv[i];
      } else if (arg == "--planner") {
        planner_name = argv[i];
      } else if (arg == "--controller") {
        controller_name = argv[i];
      } else if (arg == "--tracker-input") {
        tracker_input = argv[i];
        if (tracker_input != "full" && tracker_input != "nonstatic") {
          throw std::invalid_argument(
              "--tracker-input must be full or nonstatic");
        }
      } else if (arg == "--spin-rate") {
        std::size_t parsed = 0;
        motion = {core::ChassisMotionMode::kSpin, std::stod(argv[i], &parsed)};
        if (argv[i][parsed] != '\0' || !motion.valid()) {
          throw std::invalid_argument(
              "--spin-rate requires a finite nonzero value in rad/s");
        }
      } else if (arg == "--spin-schedule") {
        spin_schedule_spec = argv[i];
      } else if (arg == "--max-yaw-rate") {
        std::size_t parsed = 0;
        const double rate = std::stod(argv[i], &parsed);
        if (argv[i][parsed] != '\0' || !std::isfinite(rate) || rate <= 0.0
            || rate > 30.0) {
          throw std::invalid_argument(
              "--max-yaw-rate requires a finite value in (0, 30] rad/s");
        }
        max_yaw_rate_override = rate;
      } else if (arg == "--duration") {
        duration = std::stod(argv[i]);
      } else if (arg == "--goal") {
        target.x() = std::stod(argv[i]);
        if (++i == argc) {
          throw std::invalid_argument("goal requires X Y");
        }
        target.y() = std::stod(argv[i]);
        has_goal = true;
      } else if (arg == "--record") {
        record_options.directory = argv[i];
      } else if (arg == "--record-stationary-stop") {
        record_options.stationary_stop_s = std::stod(argv[i]);
      } else if (arg == "--record-start-motion") {
        record_options.start_motion_s = std::stod(argv[i]);
      } else if (arg == "--record-event-hold") {
        record_options.event_hold_s = std::stod(argv[i]);
      } else if (arg == "--capture") {
        capture_directory = argv[i];
      } else if (arg == "--capture-label") {
        capture_label = argv[i];
      } else if (arg == "--capture-warmup") {
        capture_warmup_s = std::stod(argv[i]);
      } else if (arg == "--ego-pattern") {
        ego_pattern = argv[i];
      } else if (arg == "--ego-speed") {
        ego_speed = std::stod(argv[i]);
      } else if (arg == "--dynamic-config") {
        dynamic_config_path = argv[i];
      } else {
        throw std::invalid_argument("unknown option: " + arg);
      }
    }
    if (settle_steps < 0 || settle_steps > 100000) {
      throw std::invalid_argument("settle-steps must be in [0, 100000]");
    }
    if (!target.allFinite() || !std::isfinite(duration) || duration < 0
        || duration > 86400 || (require_arrival && (!has_goal || duration <= 0))
        || (fast && duration <= 0) || snapshot.empty()) {
      throw std::invalid_argument(
          "invalid goal/duration; fast requires bounded duration; "
          "require-arrival requires goal");
    }
    if (!autoaim_snapshot.empty() && autoaim_config.empty()) {
      throw std::invalid_argument("autoaim-snapshot requires autoaim-config");
    }
    if (ego_pattern != "none" && ego_pattern != "spin"
        && ego_pattern != "translate_spin") {
      throw std::invalid_argument(
          "--ego-pattern must be none, spin or translate_spin");
    }
    if (!std::isfinite(ego_speed) || ego_speed < 0
        || !std::isfinite(capture_warmup_s) || capture_warmup_s < 0) {
      throw std::invalid_argument("invalid ego speed or capture warmup");
    }
    common::recording::validateOptions(record_options);
    auto motion_schedule = simulation::MotionSchedule::parse(
        spin_schedule_spec);
    if (!autoaim_config.empty() && autoaim_snapshot.empty()) {
      autoaim_snapshot = snapshot.parent_path() / "autoaim.json";
    }
    auto sim_config = simulation::loadConfig(config);
#ifdef PURE_NAV_SIM_AUTOAIM
    simulation::AutoAimSimulationConfig aim_config;
    if (!autoaim_config.empty()) {
      if (sim_config.backend != "gazebosim") {
        throw std::invalid_argument(
            "autoaim simulation requires Gazebo Sim joint control");
      }
      aim_config = simulation::loadAutoAimSimulationConfig(autoaim_config);
      if (!autoaim_log.empty()) {
        aim_config.diagnostic_log = autoaim_log;
      }
      const auto output = std::filesystem::weakly_canonical(autoaim_snapshot);
      for (const auto& source :
           {config, sim_config.world, autoaim_config, snapshot,
            std::filesystem::path(snapshot.string() + ".goal.json")}) {
        (void)source;
        if (output == std::filesystem::weakly_canonical(source)) {
          throw std::invalid_argument(
              "autoaim snapshot must not overwrite configs, world or "
              "navigation outputs");
        }
      }
      if (std::filesystem::weakly_canonical(snapshot)
              == std::filesystem::weakly_canonical(autoaim_config)
          || std::filesystem::weakly_canonical(snapshot.string() + ".goal.json")
                 == std::filesystem::weakly_canonical(autoaim_config)) {
        throw std::invalid_argument(
            "navigation outputs must not overwrite autoaim config");
      }
    }
#else
    if (!autoaim_config.empty()) {
      throw std::invalid_argument("autoaim simulation is not built");
    }
#endif
    sim_config.render_sensors = sim_config.render_sensors || render_sensors;
    if (sim_config.backend == "ignition") {
      throw std::invalid_argument(
          "Ignition supports ISimulation through pure_nav_simulation_cli; "
          "navigation requires lidar and terrain extensions");
    }
    for (const auto& output :
         {snapshot, std::filesystem::path(snapshot.string() + ".goal.json")}) {
      for (const auto& source : {config, sim_config.world}) {
        if (std::filesystem::weakly_canonical(output)
            == std::filesystem::weakly_canonical(source)) {
          throw std::invalid_argument(
              "simulation snapshot/mailbox must not overwrite config/world");
        }
      }
    }
    if (!record_options.directory.empty()) {
      for (const auto& source :
           {config, sim_config.world, snapshot,
            std::filesystem::path(snapshot.string() + ".goal.json")}) {
        if (std::filesystem::weakly_canonical(record_options.directory)
            == std::filesystem::weakly_canonical(source)) {
          throw std::invalid_argument(
              "recording directory must not overwrite configs, world or "
              "navigation outputs");
        }
      }
    }
    if (std::abs(sim_config.step_size_s - .001) > 1e-9) {
      throw std::invalid_argument(
          "navigation simulation requires 0.001 s physics step");
    }
    auto planner = create<core::IPlan>(*planner::makeFactoryFor(planner_name));
    auto controller = create<core::IControl>(
        *controller::makeFactoryFor(controller_name));
    if (check) {
      const bool available = sim_config.backend == "gazebosim"
                               ? simulation::gazeboSimAvailable()
                           : sim_config.backend == "mujoco"
                               ? simulation::mujocoAvailable()
                               : simulation::gazeboClassicAvailable();
      std::cout << "simulation navigation config valid; truth localization and "
                   "terrain; backend="
                << sim_config.backend << "; available=" << available << '\n';
      return 0;
    }
    auto product = simulation::makeFactory(sim_config)->createTypedProduct();
    auto& simulation = *product;
    auto* gz_sim = dynamic_cast<simulation::GazeboSim*>(product.get());
    core::PointCloudMap nonstatic_returns;
    auto scan = [&](const core::DataHeader& h,
                    simulation::LidarScanMeta* meta = nullptr) {
      if (meta) {
        *meta = {};
      }
#ifdef PURE_NAV_HAS_GAZEBO_SIM
      if (gz_sim) {
        return gz_sim->lidar(h, &nonstatic_returns, meta);
      }
#endif
#ifdef PURE_NAV_HAS_MUJOCO
      if (auto* sim = dynamic_cast<simulation::MujocoSim*>(product.get())) {
        return sim->lidar(h, &nonstatic_returns);
      }
#endif
#ifdef PURE_NAV_HAS_GAZEBO_CLASSIC
      return dynamic_cast<simulation::GazeboClassic&>(*product).lidar(h);
#else
      throw std::runtime_error("simulation backend unavailable");
#endif
    };
    auto terrainTruth = [&](const core::DataHeader& h) {
#ifdef PURE_NAV_HAS_GAZEBO_SIM
      if (auto* sim = dynamic_cast<simulation::GazeboSim*>(product.get())) {
        return sim->terrainTruth(h);
      }
#endif
#ifdef PURE_NAV_HAS_MUJOCO
      if (auto* sim = dynamic_cast<simulation::MujocoSim*>(product.get())) {
        return sim->terrainTruth(h);
      }
#endif
#ifdef PURE_NAV_HAS_GAZEBO_CLASSIC
      return dynamic_cast<simulation::GazeboClassic&>(*product).terrainTruth(h);
#else
      throw std::runtime_error("simulation backend unavailable");
#endif
    };
    simulation.init();
    simulation.start();
    // Let the rigid body settle onto its actual support before sampling truth.
    for (int i = 0; i < settle_steps; ++i) {
      simulation.step();
    }
    simulation::NavigationFrames navigation_frames(sim_config.base_height_m);
    navigation_frames.initialize(simulation.state());
    std::unique_ptr<app::NavigationRecorder> recorder;
    if (!record_options.directory.empty()) {
      recorder = std::make_unique<app::NavigationRecorder>(record_options);
    }
#ifdef PURE_NAV_SIM_AUTOAIM
    std::unique_ptr<simulation::AutoAimSimulation> autoaim;
    if (!autoaim_config.empty()) {
      autoaim = std::make_unique<simulation::AutoAimSimulation>(
          aim_config, dynamic_cast<simulation::GazeboSim&>(simulation),
          autoaim_snapshot);
    }
    if (camera_smoke) {
      if (!autoaim) {
        throw std::invalid_argument(
            "--camera-smoke requires --autoaim-config and "
            "--autoaim-snapshot");
      }
      const auto base = nowNs();
      for (int tick = 0; tick < 15; ++tick) {
        core::DataHeader header{base + tick * 20000000LL,
                                static_cast<std::uint64_t>(tick + 1), 987654,
                                core::Frame::kMap};
        autoaim->update(header);
        for (int i = 0; i < 20; ++i) {
          simulation.step();
        }
      }
      autoaim->stop({base + 300000000LL, 16, 987654, core::Frame::kMap});
      simulation.stop();
      return 0;
    }
#endif
    core::RobotCapability robot;
    robot.configured = true;
    robot.length_m = sim_config.length_m;
    robot.width_m = sim_config.width_m;
    robot.height_m = sim_config.height_m;
    robot.safety_margin_m = .1;
    robot.max_speed_mps = .8;
    robot.max_yaw_rate_rps = max_yaw_rate_override.value_or(
        sim_config.max_yaw_rate_rps);
    robot.max_uphill_rad = .15;
    robot.max_downhill_rad = .15;
    robot.max_cross_slope_rad = .15;
    robot.max_step_up_m = .05;
    robot.max_drop_down_m = .05;
    const auto session = static_cast<std::uint64_t>(wallMs()) * 1000
                       + getpid() % 1000;
    core::NavigationState state;
    core::TerrainMap terrain;
    perception::DynamicPipelineOptions pipeline_options;
    if (dynamic_config_path.empty()) {
      pipeline_options.tracker = perception::loadDynamicTrackerOptions(
          PURE_NAV_DYNAMIC_TRACKER_CONFIG);
    } else {
      pipeline_options.tracker = perception::loadDynamicTrackerOptions(
          dynamic_config_path);
    }
    if (dynamic_m_detector) {
      pipeline_options.segmentation =
          perception::MotionSegmentationMode::kMDetector;
    }
    perception::DynamicPipeline dynamic_pipeline(pipeline_options);
    CaptureWriter capture;
    bool capture_enabled = !capture_directory.empty();
    if (capture_enabled
        && !capture.open(capture_directory, capture_label, config, sim_config,
                         duration, ego_pattern, ego_speed, capture_warmup_s)) {
      throw std::runtime_error("cannot create capture directory/files");
    }
    bool have_last_gpu_sequence = false;
    std::uint64_t last_gpu_sequence = 0;
    std::shared_ptr<const core::GridMap2D> surface;
    core::PointCloudMap cloud, esdf;
    core::Trajectory global, local;
    simulation::StuckRecovery recovery;
    using simulation::RecoveryPhase;
    auto recovery_phase = RecoveryPhase::kTracking;
    double previous_tracking_speed = 0.;
    core::NavigationGoal goal;
    goal.task_id = 1;
    goal.task = has_goal ? core::NavigationTask::kGoTo
                         : core::NavigationTask::kHold;
    goal.target.position = target;
    goal.target.position.z() =
        navigation_frames.basePose(simulation.state()).position.z();
    goal.position_tolerance_m = .12;
    goal.heading_tolerance_rad = .12;
    app::GoalMailbox mailbox;
    perception::RogMap occupancy_mapper;
    std::shared_ptr<const core::GridMap3D> occupancy;
    auto debugFrames = [&]() {
      std::vector<ui::DebugFrame> frames{
          { "map",                              {}},
          {"odom", navigation_frames.mapFromOdom()}
      };
      if (auto* sim = dynamic_cast<simulation::GazeboSim*>(product.get())) {
        for (const auto& frame : sim->controlState().frames) {
          frames.push_back({frame.first, frame.second});
        }
      }
      return frames;
    };
    const auto start = std::chrono::steady_clock::now();
    std::vector<double> local_times;
    std::size_t local_calls = 0;
    std::size_t arrival_tick = 0;
    const auto initial_pose = simulation.state().pose;
    const auto quatYaw = [](const core::Quaterniond& q) {
      return std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()),
                        1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
    };
    const double hold_world_yaw = quatYaw(initial_pose.orientation);
    bool world_yaw_hold_active = false;
    if (gz_sim) {
#ifdef PURE_NAV_SIM_AUTOAIM
      if (!autoaim) {
        gz_sim->setGimbalWorldYawHold(
            hold_world_yaw, 0.0, std::max(12.0, robot.max_yaw_rate_rps + 4.0));
        world_yaw_hold_active = true;
      }
#else
      gz_sim->setGimbalWorldYawHold(
          hold_world_yaw, 0.0, std::max(12.0, robot.max_yaw_rate_rps + 4.0));
      world_yaw_hold_active = true;
#endif
    }
    simulation::SentryChassisBridge sentry_bridge;
    double max_measured_yaw_rate = 0.0;
    double max_gimbal_world_yaw_drift = 0.0;
    double last_commanded_yaw_rate = 0.0;
    core::ChassisMotion previous_motion = motion;
    double path_length = 0.;
    core::Vec3d previous_position = initial_pose.position;
    const auto clock_origin = nowNs();
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    std::size_t tick = 0, valid_commands = 0;
    bool arrived = false;
    std::string goal_status = "idle";
    const auto total_ticks = static_cast<std::size_t>(duration / .02);
    while (!stopping && (duration == 0 || tick < total_ticks)) {
      const auto truth = simulation.state();
      path_length += (truth.pose.position - previous_position).head<2>().norm();
      previous_position = truth.pose.position;
      // 控制与规划统一使用确定性 20 ms 逻辑时钟，避免实时调度抖动误触发
      // 控制器历史复位并打断小陀螺角加速度斜坡。
      const auto now = clock_origin
                     + static_cast<core::Timestamp>(tick) * 20000000;
      motion_schedule.advance(tick * 0.02, motion);
      const auto odom = navigation_frames.odometry(
          truth, {now, tick + 1, session, core::Frame::kOdom});
      state = navigation_frames.mapState(odom);
#ifdef PURE_NAV_SIM_AUTOAIM
      if (autoaim) {
        timed(profile, profile_stages, "autoaim",
              [&] { autoaim->update(state.header); });
      }
#endif
      goal.header = state.header;
      goal.valid_until_ns = now + 500000000;
      if (recorder) {
        recorder->recordState(state);
      }
      if (tick % 10 == 0) {
        terrain = timed(profile, profile_stages, "terrain_truth",
                        [&] { return terrainTruth(state.header); });
        surface = timed(profile, profile_stages, "surface_snapshot", [&] {
          return std::make_shared<const core::GridMap2D>(terrain.surface);
        });
        simulation::LidarScanMeta lidar_meta;
        cloud = timed(profile, profile_stages, "lidar_scan",
                      [&] { return scan(state.header, &lidar_meta); });
        const bool duplicate_gpu_scan = capture_enabled && lidar_meta.from_gpu
                                     && have_last_gpu_sequence
                                     && lidar_meta.source_sequence
                                            == last_gpu_sequence;
        core::TerrainInput input;
        input.state = state;
        input.robot = robot;
        // full 与实车一致，把完整扫描交给聚类跟踪器，可复现假动态航迹；
        // nonstatic 只喂后端筛出的动态回波，用于对照真实运动目标。
        input.registered_scan = (tracker_input == "nonstatic"
                                 && nonstatic_returns.complete)
                                  ? nonstatic_returns
                                  : cloud;
        // 与扫描生产者使用同一物理雷达挂载，避免射线清空从虚构的底盘点出发。
        input.sensor_pose = truth.pose;
        input.sensor_pose.position += truth.pose.orientation
                                    * core::Vec3d(0, 0, .35);
        if (gz_sim) {
          for (const auto& frame : gz_sim->controlState().frames) {
            if (frame.first == "lidar") {
              input.sensor_pose = frame.second;
            }
          }
        }
        if (!duplicate_gpu_scan) {
          terrain.dynamic_obstacles = timed(
              profile, profile_stages, "dynamic_pipeline",
              [&] { return dynamic_pipeline.update(input); });
        }
        if (cloud.complete && !cloud.points.empty()) {
          if (nonstatic_returns.complete) {
            input.registered_scan = cloud;
          }
          occupancy = timed(profile, profile_stages, "occupancy_mapper",
                            [&] { return occupancy_mapper.update(input); });
          esdf = timed(profile, profile_stages, "esdf_slice", [&] {
            return occupancy_mapper.distanceSlice(state.pose.position.z() + .2);
          });
        }
        if (!fast) {
          if (const auto web_goal = timed(
                  profile, profile_stages, "goal_mailbox", [&] {
                    return mailbox.poll(snapshot.string() + ".goal.json", state,
                                        wallMs(), now);
                  })) {
            if (web_goal->task_id != goal.task_id
                || web_goal->task != goal.task) {
              global = {};
              local = {};
              controller->init();
              previous_tracking_speed = 0.;
            }
            goal = *web_goal;
          }
          goal_status = mailbox.status();
          if (const auto web_motion = mailbox.pollMotion(
                  snapshot.string() + ".motion.json", state, wallMs())) {
            motion = *web_motion;
          }
        }
        if (recorder) {
          recorder->recordScan(cloud);
          recorder->recordTerrain(terrain, state);
          recorder->recordGoal(goal);
        }
        if (capture_enabled && !duplicate_gpu_scan && cloud.complete
            && !cloud.points.empty()) {
          std::vector<simulation::ActorTruth> actor_truth;
          if (gz_sim) {
            actor_truth = gz_sim->actorTruth();
          }
          capture.writeFrame(input, cloud, actor_truth, truth.time_s,
                             lidar_meta);
          if (lidar_meta.from_gpu && lidar_meta.source_sequence != 0) {
            have_last_gpu_sequence = true;
            last_gpu_sequence = lidar_meta.source_sequence;
          }
        }
      }
      if (ego_pattern != "none") {
        core::Vec3d linear = core::Vec3d::Zero();
        core::Vec3d angular = core::Vec3d::Zero();
        if (ego_pattern == "translate_spin") {
          const core::Vec3d world_velocity(ego_speed, 0, 0);
          linear = truth.pose.orientation.conjugate() * world_velocity;
          linear.z() = 0;
        }
        if (motion.mode == core::ChassisMotionMode::kSpin) {
          angular.z() = motion.spin_rate_rps;
        }
        last_commanded_yaw_rate = angular.z();
        max_measured_yaw_rate = std::max(max_measured_yaw_rate,
                                         std::abs(state.angular_velocity.z()));
        simulation.setVelocity(linear, angular);
        previous_tracking_speed = linear.head<2>().norm();
        ++tick;
        timed(profile, profile_stages, "physics", [&] {
          for (int i = 0; i < 20; ++i) {
            simulation.step();
          }
        });
        if (!fast) {
          std::this_thread::sleep_until(start
                                        + std::chrono::milliseconds(tick * 20));
        }
        continue;
      }
      auto recovery_update = timed(
          profile, profile_stages, "stuck_recovery", [&] {
            return recovery.update(now, state, goal, terrain, robot,
                                   previous_tracking_speed);
          });
      if (recovery_update.phase != recovery_phase) {
        recovery_phase = recovery_update.phase;
        if (trace) {
          std::cerr << "recovery="
                    << simulation::recoveryPhaseName(recovery_phase)
                    << " tick=" << tick
                    << " position=" << state.pose.position.transpose() << '\n';
        }
        if (recovery_phase == RecoveryPhase::kBackingOff
            || recovery_phase == RecoveryPhase::kBlocked
            || recovery_phase == RecoveryPhase::kReplanning) {
          controller->init();
        }
        if (recorder) {
          const bool important = recovery_phase == RecoveryPhase::kBackingOff
                              || recovery_phase == RecoveryPhase::kReplanning
                              || recovery_phase == RecoveryPhase::kBlocked;
          recorder->recordEvent(now, "recovery",
                                simulation::recoveryPhaseName(recovery_phase),
                                important);
        }
      }
      const bool mode_changed = motion.mode != previous_motion.mode
                             || motion.spin_rate_rps
                                    != previous_motion.spin_rate_rps;
      previous_motion = motion;
      const bool safety_hold = goal_status == "cancelled"
                            || goal_status == "expired"
                            || goal_status == "rejected";
      const bool idle_spin_active =
          goal.task == core::NavigationTask::kHold && !safety_hold
          && recovery_phase != RecoveryPhase::kBlocked
          && (motion.mode == core::ChassisMotionMode::kSpin
              || std::abs(last_commanded_yaw_rate) > 1e-6);
      if (recovery_phase == RecoveryPhase::kBackingOff) {
        global = {};
        local = std::move(recovery_update.trajectory);
      } else if (goal.task != core::NavigationTask::kHold
                 && recovery_phase != RecoveryPhase::kBlocked) {
        core::PlanningInput input{state, goal, terrain, robot, motion};
        const bool replan = recovery_phase == RecoveryPhase::kReplanning
                         || mode_changed;
        if (replan || tick % 10 == 0
            || global.status != core::PlanStatus::kReady) {
          global = timed(profile, profile_stages, "global_plan",
                         [&] { return planner->globalPlan(input); });
        }
        if (replan || tick % 5 == 0) {
          const auto before = std::chrono::steady_clock::now();
          local = timed(profile, profile_stages, "local_plan",
                        [&] { return planner->localPlan(input, global); });
          const auto elapsed = std::chrono::steady_clock::now() - before;
          const bool planning = global.status == core::PlanStatus::kReady
                             && local.status != core::PlanStatus::kArrived;
          if (fast && planning) {
            ++local_calls;
            if (local.status == core::PlanStatus::kReady) {
              local_times.push_back(
                  std::chrono::duration<double, std::milli>(elapsed).count());
            }
          }
          if (trace && (planning || global.status == core::PlanStatus::kArrived)
              && local.status != core::PlanStatus::kReady
              && local.status != core::PlanStatus::kArrived) {
            const auto& obstacles = terrain.dynamic_obstacles;
            const auto first = std::min_element(
                obstacles.begin(), obstacles.end(),
                [](const auto& a, const auto& b) {
                  return a.valid_until_ns < b.valid_until_ns;
                });
            // 仅记录现场数据，便于区分预测有效期不足和求解耗时。
            std::cerr
                << (planning ? "local_rejected" : "hold_rejected")
                << " tick=" << tick
                << " status=" << static_cast<int>(local.status) << " reason="
                << core::planRejectReasonName(local.diagnostic.reason)
                << " detail="
                << core::planRejectReasonName(local.diagnostic.detail)
                << " reject_pos=" << local.diagnostic.position.transpose()
                << " reject_index=" << local.diagnostic.index
                << " reject_sample=" << local.diagnostic.sample_index
                << " obstacles=" << obstacles.size() << " min_prediction_ns="
                << (first == obstacles.end() ? -1 : first->valid_until_ns - now)
                << " elapsed_ms="
                << std::chrono::duration<double, std::milli>(elapsed).count()
                << '\n';
          }
        }
        // The simulation state machine owns escape attempts for all planners.
        if (global.recovering) {
          global = {};
        }
        if (local.recovering) {
          local = {};
        }
      } else if (idle_spin_active) {
        global = {};
        local = {};
        local.header = state.header;
        local.valid_until_ns = now + 500000000;
        local.task_id = goal.task_id;
        local.terrain_session = terrain.surface.header.session;
        local.terrain_sequence = terrain.surface.header.sequence;
        local.status = core::PlanStatus::kArrived;
        core::TrajectoryPoint hold_point{};
        hold_point.pose = state.pose;
        local.waypoints.push_back(hold_point);
      } else {
        global = {};
        local = {};
      }
      if (recorder) {
        recorder->recordTrajectory(global, true);
        recorder->recordTrajectory(local, false);
      }
      if (trace && tick % 100 == 0) {
        navigation::detail::TerrainGuard guard(terrain.surface, robot, now,
                                               1000000000);
        std::cerr << "tick=" << tick << " start="
                  << guard.point(state.pose.position.x(),
                                 state.pose.position.y())
                  << " target="
                  << guard.point(goal.target.position.x(),
                                 goal.target.position.y())
                  << " global=" << static_cast<int>(global.status)
                  << " local=" << static_cast<int>(local.status) << '\n';
      }
      const auto& control_robot = recovery_phase == RecoveryPhase::kBackingOff
                                    ? recovery_update.robot
                                    : robot;
      core::ControlInput control{now,     .02,           state, local,
                                 terrain, control_robot, motion};
      // 只有携带真实任务终点的轨迹才能用任务容差。其余轨迹的末点可能
      // 只是局部前视点，保留原有仿真控制器的跟踪容差。
      if (local.goal_position) {
        control.goal_position_tolerance_m = goal.position_tolerance_m;
      }
      const auto command = timed(profile, profile_stages, "control",
                                 [&] { return controller->control(control); });
      if (recorder) {
        recorder->recordCommand(command);
      }
      const double big_yaw_ccw_rad = gz_sim
                                       ? gz_sim->controlState().gimbal_yaw_rad
                                       : 0.0;
      const auto decoded = sentry_bridge.roundTrip(command, now,
                                                   big_yaw_ccw_rad);
      core::Vec3d angular = decoded.angular;
      core::Vec3d linear = decoded.linear;
      if (decoded.valid) {
        ++valid_commands;
      }
      last_commanded_yaw_rate = angular.z();
      max_measured_yaw_rate = std::max(max_measured_yaw_rate,
                                       std::abs(state.angular_velocity.z()));
      if (gz_sim && world_yaw_hold_active) {
        const double chassis_yaw = quatYaw(truth.pose.orientation);
        const double gimbal_world_yaw = chassis_yaw + big_yaw_ccw_rad;
        const double drift = std::abs(std::remainder(
            gimbal_world_yaw - hold_world_yaw, 2.0 * std::acos(-1.0)));
        max_gimbal_world_yaw_drift = std::max(max_gimbal_world_yaw_drift,
                                              drift);
      }
      if (trace && tick % 100 == 0) {
        std::cerr << "pose=" << state.pose.position.transpose()
                  << " command=" << linear.transpose()
                  << " yaw_rate_rps=" << angular.z()
                  << " measured_yaw_rate_rps=" << state.angular_velocity.z()
                  << " big_yaw_rad=" << big_yaw_ccw_rad;
        if (local.waypoints.size() > 1) {
          std::cerr << " next=" << local.waypoints[1].pose.position.transpose()
                    << " t=" << local.waypoints[1].time_from_start_s;
        }
        std::cerr << '\n';
      }
      simulation.setVelocity(linear, angular);
      previous_tracking_speed = local.recovering ? 0. : linear.head<2>().norm();
      arrived = goal.task != core::NavigationTask::kHold
             && local.status == core::PlanStatus::kArrived;
      if (arrived && !arrival_tick) {
        arrival_tick = tick + 1;
        if (recorder) {
          recorder->recordEvent(now, "arrived", "", false);
        }
      }
      if (tick % 2 == 0) {
        if (trace_poses) {
          const auto& rotation = truth.pose.orientation;
          std::cerr << "sample " << tick * .02 << ' '
                    << truth.pose.position.transpose() << ' ' << rotation.w()
                    << ' ' << rotation.vec().transpose() << ' ' << arrived
                    << '\n';
        }
        timed(profile, profile_stages, "debug_snapshot", [&] {
          ui::writeDebugSnapshot(snapshot, state, cloud, global, local,
                                 {occupancy, goal, !fast, goal_status, surface,
                                  esdf, debugFrames()});
        });
      }
      timed(profile, profile_stages, "physics", [&] {
        for (int i = 0; i < 20; ++i) {
          simulation.step();
        }
      });
      ++tick;
      if (!fast) {
        std::this_thread::sleep_until(start
                                      + std::chrono::milliseconds(tick * 20));
      }
    }
    simulation.setVelocity(core::Vec3d::Zero(), core::Vec3d::Zero());
    simulation.step();
    const auto final = simulation.state();
#ifdef PURE_NAV_SIM_AUTOAIM
    if (autoaim) {
      autoaim->stop(
          {fast ? clock_origin + static_cast<core::Timestamp>(tick) * 20000000
                : nowNs(),
           tick + 1, session, core::Frame::kCamera});
    }
#endif
    simulation.stop();
    if (recorder) {
      recorder->close();
    }
    const std::size_t captured_frames = capture.frame_index;
    capture.close();
    // Publish a terminal non-tracking frame so a closed simulation cannot
    // accept further goals during the HTTP service's stale-data grace period.
    state.header.stamp_ns =
        fast ? clock_origin + static_cast<core::Timestamp>(tick) * 20000000
             : nowNs();
    state = navigation_frames.mapState(
        navigation_frames.odometry(final, state.header));
    state.state = core::LocalizationState::kLost;
    state.valid_until_ns = 0;
    ui::writeDebugSnapshot(
        snapshot, state, cloud, {}, {},
        {occupancy, goal, false, "stopped", surface, esdf, debugFrames()});
    path_length += (final.pose.position - previous_position).head<2>().norm();
    const double distance = (final.pose.position - target).head<2>().norm();
    std::sort(local_times.begin(), local_times.end());
    const auto quantile = [&](double q) {
      return local_times.empty()
               ? 0.
               : local_times[std::size_t(std::ceil(local_times.size() * q))
                             - 1];
    };
    std::cout << "{\"steps\":" << tick * 20
              << ",\"path_length_m\":" << path_length;
    if (fast) {
      std::cout << ",\"first_arrival_s\":"
                << (arrival_tick ? (arrival_tick - 1) * .02 : -1.)
                << ",\"local_calls\":" << local_calls
                << ",\"local_ready\":" << local_times.size()
                << ",\"local_p50_ms\":" << quantile(.5)
                << ",\"local_p95_ms\":" << quantile(.95);
    }
    std::cout
        << ",\"valid_commands\":" << valid_commands << ",\"displacement_m\":"
        << (final.pose.position - initial_pose.position).head<2>().norm()
        << ",\"captured_frames\":" << captured_frames
        << ",\"goal_distance_m\":" << distance
        << ",\"arrived\":" << (arrived ? "true" : "false")
        << ",\"motion_mode\":\""
        << (motion.mode == core::ChassisMotionMode::kSpin ? "spin" : "normal")
        << "\",\"spin_rate_rps\":" << motion.spin_rate_rps
        << ",\"max_measured_yaw_rate_rps\":" << max_measured_yaw_rate
        << ",\"gimbal_world_yaw_drift_rad\":" << max_gimbal_world_yaw_drift
        << ",\"sentry_protocol_frames\":" << sentry_bridge.frames()
        << ",\"sentry_protocol_crc_errors\":" << sentry_bridge.crcErrors()
        << ",\"position\":[" << final.pose.position.x() << ','
        << final.pose.position.y() << ',' << final.pose.position.z() << ']';
#ifdef PURE_NAV_SIM_AUTOAIM
    std::cout << ",\"autoaim_valid_solutions\":"
              << (autoaim ? autoaim->validSolutions() : 0)
              << ",\"autoaim_angular_error_rad\":"
              << (autoaim ? autoaim->angularError() : 0);
#endif
    if (recorder) {
      const auto status = recorder->status();
      std::cout << ",\"recording_files\":" << status.files
                << ",\"recording_packets\":" << status.packets
                << ",\"recording_dropped\":" << status.dropped;
    }
    if (profile) {
      double total_ms = 0;
      std::cout << ",\"profile\":{\"sim_time_s\":" << duration
                << ",\"ticks\":" << tick << ",\"stages\":{";
      bool first = true;
      for (const auto& [name, samples] : profile_stages) {
        if (samples.empty()) {
          continue;
        }
        std::vector<double> sorted = samples;
        std::sort(sorted.begin(), sorted.end());
        double sum = 0;
        for (const auto value : sorted) {
          sum += value;
        }
        const auto percentile = [&](double q) {
          return sorted[std::size_t(std::ceil(sorted.size() * q)) - 1];
        };
        if (!first) {
          std::cout << ',';
        }
        first = false;
        std::cout << "\"" << name << "\":{\"calls\":" << samples.size()
                  << ",\"total_ms\":" << sum
                  << ",\"mean_ms\":" << sum / samples.size()
                  << ",\"p50_ms\":" << percentile(.5)
                  << ",\"p95_ms\":" << percentile(.95)
                  << ",\"max_ms\":" << sorted.back() << '}';
        total_ms += sum;
      }
      std::cout << "},\"stages_total_ms\":" << total_ms << '}';
    }
    std::cout << "}\n";
    return require_arrival && (!arrived || distance > .2) ? 2 : 0;
  } catch (const std::exception& e) {
    std::cerr << "simulation navigation: " << e.what() << '\n';
    return 1;
  }
}
