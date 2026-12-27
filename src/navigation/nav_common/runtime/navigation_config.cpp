#include <fstream>
#include <sstream>

#include "config/yaml.hpp"
#include "map_io.hpp"
#include "nav_common/runtime/navigation_runtime.hpp"
#include "perception/terrain/dynamic_pipeline.hpp"

namespace pure::app {
  NavigationConfig loadNavigationConfig(const std::filesystem::path& path) {
    namespace cfg = common::config;
    const auto root = cfg::load(path);
    cfg::keys(root,
              {"version", "mode", "motion", "algorithms", "prior_map",
               "output_map", "backend", "scans", "scheduling", "debug_snapshot",
               "input", "occupancy_mapping", "web_goals", "frames",
               "dynamic_tracker", "dynamic_tracker_file", "recording"},
              "navigation process");
    cfg::version(root);

    NavigationConfig c;
    if (const auto frames = root["frames"]) {
      cfg::keys(frames, {"lidar_mount", "vehicle_file", "source"},
                "navigation.frames");
      if (const auto mount_node = frames["lidar_mount"]) {
        if (!mount_node.IsScalar()) {
          throw std::invalid_argument(
              "frames.lidar_mount must be chassis or gimbal");
        }
        const auto mount = mount_node.as<std::string>();
        if (mount != "chassis" && mount != "gimbal") {
          throw std::invalid_argument(
              "frames.lidar_mount must be chassis or gimbal");
        }
        c.explicit_mount = true;
        c.lidar_mount = mount == "chassis" ? LidarMount::kChassis
                                           : LidarMount::kGimbal;
      }
      if (const auto source_node = frames["source"]) {
        if (!source_node.IsScalar()) {
          throw std::invalid_argument(
              "frames.source must be backend, sentry_v5 or sim_mcu");
        }
        const auto source = source_node.as<std::string>();
        if (source == "backend") {
          c.frame_source = FrameSource::kBackend;
        } else if (source == "sentry_v5") {
          c.frame_source = FrameSource::kSentryV5;
        } else if (source == "sim_mcu") {
          c.frame_source = FrameSource::kSimMcu;
        } else {
          throw std::invalid_argument(
              "frames.source must be backend, sentry_v5 or sim_mcu");
        }
        c.explicit_mount = true;
      }
      if (const auto vehicle_node = frames["vehicle_file"]) {
        if (!vehicle_node.IsScalar()) {
          throw std::invalid_argument("frames.vehicle_file must be a path");
        }
        c.vehicle_file = cfg::resolve(path, vehicle_node.as<std::string>());
        if (c.vehicle_file.empty()
            || !std::filesystem::is_regular_file(c.vehicle_file)) {
          throw std::invalid_argument(
              "frames.vehicle_file must exist and be a regular file");
        }
        c.explicit_mount = true;
      }
      if (c.frame_source != FrameSource::kBackend && c.vehicle_file.empty()) {
        throw std::invalid_argument(
            "frames.source sentry_v5/sim_mcu requires frames.vehicle_file");
      }
    }
    c.web_goals = root["web_goals"].as<bool>(false);
    c.occupancy_mapping = root["occupancy_mapping"].as<bool>(true);
    const auto mode = cfg::value<std::string>(root, "mode");
    const auto motion = cfg::value<std::string>(root, "motion");
    if (mode != "mapping" && mode != "navigation") {
      throw std::invalid_argument("invalid navigation mode");
    }
    if (motion != "remote" && motion != "autonomous") {
      throw std::invalid_argument("invalid motion mode");
    }
    c.mapping = mode == "mapping";
    c.autonomous = motion == "autonomous";
    if (!c.mapping && !c.autonomous) {
      throw std::invalid_argument("navigation requires autonomous motion");
    }

    if (const auto scheduling = root["scheduling"]) {
      cfg::keys(scheduling,
                {"decision_hz", "global_planning_hz", "local_planning_hz"},
                "navigation.scheduling");
      c.decision_hz = scheduling["decision_hz"].as<double>(10);
      c.global_planning_hz = scheduling["global_planning_hz"].as<double>(5);
      c.local_planning_hz = scheduling["local_planning_hz"].as<double>(50);
    }
    for (const auto hz :
         {c.decision_hz, c.global_planning_hz, c.local_planning_hz}) {
      if (!std::isfinite(hz) || hz <= 0 || hz > 10000) {
        throw std::invalid_argument(
            "scheduling frequencies must be in (0,10000] Hz");
      }
    }

    const auto algorithms = root["algorithms"];
    cfg::keys(algorithms,
              {"slam", "planner", "controller", "dynamic_obstacles"},
              "navigation.algorithms");
    const auto dynamic_obstacles =
        algorithms["dynamic_obstacles"].as<std::string>("cluster_tracker");
    if (dynamic_obstacles != "cluster_tracker"
        && dynamic_obstacles != "m_detector" && dynamic_obstacles != "hybrid") {
      throw std::invalid_argument(
          "unknown dynamic obstacle segmentation algorithm");
    }
    c.use_m_detector = dynamic_obstacles == "m_detector";
    if (dynamic_obstacles == "hybrid") {
      c.dynamic_segmentation = perception::MotionSegmentationMode::kHybrid;
    } else if (dynamic_obstacles == "m_detector") {
      c.dynamic_segmentation = perception::MotionSegmentationMode::kMDetector;
    } else {
      c.dynamic_segmentation = perception::MotionSegmentationMode::kNone;
    }
    if (root["dynamic_tracker_file"]) {
      const auto file = cfg::resolve(
          path, cfg::value<std::string>(root, "dynamic_tracker_file"));
      if (file.empty()) {
        throw std::invalid_argument("dynamic_tracker_file must not be empty");
      }
      c.dynamic_tracker_options = perception::loadDynamicTrackerOptions(file);
    }
    if (const auto tracker = root["dynamic_tracker"]) {
      cfg::keys(tracker,
                {"confirmation",
                 "cluster_resolution_m",
                 "min_speed_mps",
                 "max_speed_mps",
                 "association_gate_m",
                 "measurement_noise_m",
                 "process_noise_mps2",
                 "prediction_valid_s",
                 "max_coast_s",
                 "max_lost_frames",
                 "max_static_frames",
                 "min_confirm_hits",
                 "max_object_radius_m",
                 "min_cluster_points",
                 "confirmation_window_s",
                 "confirmation_min_hits",
                 "confirmation_min_span_s",
                 "confirmation_min_displacement_m",
                 "direction_consistency_min",
                 "regression_rms_max_m",
                 "max_candidate_count",
                 "max_candidate_observations",
                 "max_frame_gap_s",
                 "static_support"},
                "navigation.dynamic_tracker");
      auto& t = c.dynamic_tracker_options;
      if (tracker["confirmation"]) {
        const auto confirmation = tracker["confirmation"].as<std::string>();
        if (confirmation == "legacy") {
          t.confirmation = perception::ConfirmationMode::kLegacy;
        } else if (confirmation == "current") {
          t.confirmation = perception::ConfirmationMode::kCurrent;
        } else if (confirmation == "window") {
          t.confirmation = perception::ConfirmationMode::kWindow;
        } else {
          throw std::invalid_argument(
              "dynamic_tracker.confirmation must be legacy, current or "
              "window");
        }
      }
      t.cluster_resolution_m = tracker["cluster_resolution_m"].as<double>(
          t.cluster_resolution_m);
      t.min_speed_mps = tracker["min_speed_mps"].as<double>(t.min_speed_mps);
      t.max_speed_mps = tracker["max_speed_mps"].as<double>(t.max_speed_mps);
      t.association_gate_m = tracker["association_gate_m"].as<double>(
          t.association_gate_m);
      t.measurement_noise_m = tracker["measurement_noise_m"].as<double>(
          t.measurement_noise_m);
      t.process_noise_mps2 = tracker["process_noise_mps2"].as<double>(
          t.process_noise_mps2);
      t.prediction_valid_s = tracker["prediction_valid_s"].as<double>(
          t.prediction_valid_s);
      t.max_coast_s = tracker["max_coast_s"].as<double>(t.max_coast_s);
      t.max_lost_frames = tracker["max_lost_frames"].as<int>(t.max_lost_frames);
      t.max_static_frames = tracker["max_static_frames"].as<int>(
          t.max_static_frames);
      t.min_confirm_hits = tracker["min_confirm_hits"].as<int>(
          t.min_confirm_hits);
      t.max_object_radius_m = tracker["max_object_radius_m"].as<double>(
          t.max_object_radius_m);
      t.min_cluster_points = tracker["min_cluster_points"].as<int>(
          t.min_cluster_points);
      t.confirmation_window_s = tracker["confirmation_window_s"].as<double>(
          t.confirmation_window_s);
      t.confirmation_min_hits = tracker["confirmation_min_hits"].as<int>(
          t.confirmation_min_hits);
      t.confirmation_min_span_s = tracker["confirmation_min_span_s"].as<double>(
          t.confirmation_min_span_s);
      t.confirmation_min_displacement_m =
          tracker["confirmation_min_displacement_m"].as<double>(
              t.confirmation_min_displacement_m);
      t.direction_consistency_min =
          tracker["direction_consistency_min"].as<double>(
              t.direction_consistency_min);
      t.regression_rms_max_m = tracker["regression_rms_max_m"].as<double>(
          t.regression_rms_max_m);
      t.max_candidate_count = tracker["max_candidate_count"].as<int>(
          t.max_candidate_count);
      t.max_candidate_observations =
          tracker["max_candidate_observations"].as<int>(
              t.max_candidate_observations);
      t.max_frame_gap_s = tracker["max_frame_gap_s"].as<double>(
          t.max_frame_gap_s);
      if (const auto support = tracker["static_support"]) {
        cfg::keys(support,
                  {"enabled", "resolution_m", "min_observation_frames",
                   "min_duration_s", "support_ratio", "local_radius_m"},
                  "navigation.dynamic_tracker.static_support");
        auto& s = t.static_support;
        s.enabled = support["enabled"].as<bool>(s.enabled);
        s.resolution_m = support["resolution_m"].as<double>(s.resolution_m);
        s.min_observation_frames = support["min_observation_frames"].as<int>(
            s.min_observation_frames);
        s.min_duration_s = support["min_duration_s"].as<double>(
            s.min_duration_s);
        s.support_ratio = support["support_ratio"].as<double>(s.support_ratio);
        s.local_radius_m = support["local_radius_m"].as<double>(
            s.local_radius_m);
      }
      // 复用聚类跟踪器的构造校验，避免无效参数进入运行时。
      try {
        perception::DynamicTracker check(t);
      } catch (const std::invalid_argument&) {
        throw std::invalid_argument(
            "invalid navigation.dynamic_tracker parameters");
      }
    }
    c.slam_algorithm = cfg::value<std::string>(algorithms, "slam");
    if (c.autonomous || algorithms["planner"]) {
      c.planner_algorithm = cfg::value<std::string>(algorithms, "planner");
    }
    if (c.autonomous || algorithms["controller"]) {
      c.controller_algorithm = cfg::value<std::string>(algorithms,
                                                       "controller");
    }
    if (c.slam_algorithm.empty() || c.planner_algorithm.empty()
        || c.controller_algorithm.empty()) {
      throw std::invalid_argument("algorithm names must not be empty");
    }

    // 以配置文件为路径基准，避免启动目录影响地图与后端的查找。
    auto resolve = [&](const std::string& name) {
      return cfg::resolve(path, name);
    };
    c.debug_snapshot = resolve(root["debug_snapshot"].as<std::string>(""));
    if (const auto recording = root["recording"]) {
      cfg::keys(
          recording,
          {"directory", "prefix", "motion_speed_mps", "motion_yaw_rate_rps",
           "start_motion_s", "stationary_stop_s", "event_hold_s", "pre_roll_s",
           "max_file_duration_s", "max_file_bytes", "queue_capacity"},
          "navigation.recording");
      c.recording.directory = resolve(
          recording["directory"].as<std::string>(""));
      c.recording.prefix = recording["prefix"].as<std::string>("pure_nav");
      c.recording.motion_speed_mps = recording["motion_speed_mps"].as<double>(
          0.05);
      c.recording.motion_yaw_rate_rps =
          recording["motion_yaw_rate_rps"].as<double>(0.1);
      c.recording.start_motion_s = recording["start_motion_s"].as<double>(0.3);
      c.recording.stationary_stop_s = recording["stationary_stop_s"].as<double>(
          10.0);
      c.recording.event_hold_s = recording["event_hold_s"].as<double>(5.0);
      c.recording.pre_roll_s = recording["pre_roll_s"].as<double>(2.0);
      c.recording.max_file_duration_s =
          recording["max_file_duration_s"].as<double>(600.0);
      c.recording.max_file_bytes = recording["max_file_bytes"].as<std::size_t>(
          256U * 1024U * 1024U);
      c.recording.queue_capacity = recording["queue_capacity"].as<std::size_t>(
          4096);
      common::recording::validateOptions(c.recording);
    }
    c.backend = resolve(root["backend"].as<std::string>(""));
    c.prior_map = resolve(root["prior_map"].as<std::string>(""));
    c.output_map = resolve(root["output_map"].as<std::string>(""));
    if (c.autonomous && c.prior_map.empty()) {
      throw std::invalid_argument("autonomous operation requires prior_map");
    }
    if (c.mapping && c.output_map.empty()) {
      throw std::invalid_argument("mapping requires output_map");
    }
    if (!c.mapping && !c.output_map.empty()) {
      throw std::invalid_argument("navigation does not write output_map");
    }

    // 连符号链接指向同一文件也视为覆盖先验地图。
    if (!c.prior_map.empty() && !c.output_map.empty()
        && (c.prior_map == c.output_map
            || (std::filesystem::exists(c.output_map)
                && std::filesystem::equivalent(c.prior_map, c.output_map)))) {
      throw std::invalid_argument("output_map must differ from prior_map");
    }

    if (root["scans"] && !root["scans"].IsSequence()) {
      throw std::invalid_argument("scans must be a sequence");
    }
    if (root["scans"]) {
      for (const auto& scan : root["scans"]) {
        auto file = resolve(scan.as<std::string>());
        if (file.empty()) {
          throw std::invalid_argument("empty scan path");
        }
        c.scans.push_back(std::move(file));
      }
    }
    if (const auto input = root["input"]) {
      cfg::keys(input,
                {"type", "driver_config", "scan_duration_ms", "min_range_m",
                 "max_range_m", "point_stride", "max_imu_gap_ms",
                 "max_packet_gap_ms"},
                "navigation.input");
      if (cfg::value<std::string>(input, "type") != "livox") {
        throw std::invalid_argument("navigation.input.type must be livox");
      }
      c.use_livox = true;
      c.livox.driver_config = resolve(
          cfg::value<std::string>(input, "driver_config"));
      if (c.livox.driver_config.empty()) {
        throw std::invalid_argument("Livox input requires driver_config");
      }
      c.livox.scan_duration_ms = input["scan_duration_ms"].as<double>(100);
      c.livox.min_range_m = input["min_range_m"].as<double>(0.5);
      c.livox.max_range_m = input["max_range_m"].as<double>(100);
      c.livox.max_imu_gap_ms = input["max_imu_gap_ms"].as<double>(50);
      c.livox.max_packet_gap_ms = input["max_packet_gap_ms"].as<double>(5);
      c.livox.point_stride = input["point_stride"].as<unsigned>(3);
      const auto& l = c.livox;
      if (!std::isfinite(l.scan_duration_ms) || l.scan_duration_ms < 10
          || l.scan_duration_ms > 1000 || !std::isfinite(l.min_range_m)
          || l.min_range_m < 0 || !std::isfinite(l.max_range_m)
          || l.max_range_m <= l.min_range_m || l.max_range_m > 1000
          || !std::isfinite(l.max_imu_gap_ms) || l.max_imu_gap_ms <= 0
          || l.max_imu_gap_ms > 50 || !std::isfinite(l.max_packet_gap_ms)
          || l.max_packet_gap_ms <= 0 || l.max_packet_gap_ms > 100
          || l.point_stride == 0 || l.point_stride > 100) {
        throw std::invalid_argument(
            "invalid navigation Livox input parameters");
      }
      if (c.autonomous || !c.backend.empty() || !c.scans.empty()) {
        throw std::invalid_argument(
            "built-in Livox input requires remote mapping without "
            "backend/scans");
      }
    }
    // 调试输出不能覆盖地图、扫描、后端或当前配置，包括符号链接别名。
    if (!c.debug_snapshot.empty()) {
      auto collides = [&](const std::filesystem::path& source) {
        auto aliases = [&](const std::filesystem::path& destination) {
          return !source.empty()
              && (destination == source
                  || (std::filesystem::exists(destination)
                      && std::filesystem::exists(source)
                      && std::filesystem::equivalent(destination, source)));
        };
        return aliases(c.debug_snapshot)
            || (c.web_goals
                && aliases(c.debug_snapshot.string() + ".goal.json"));
      };
      if (collides(std::filesystem::absolute(path).lexically_normal())
          || collides(c.prior_map) || collides(c.output_map)
          || collides(c.backend) || collides(c.livox.driver_config)) {
        throw std::invalid_argument(
            "debug snapshot/mailbox must not overwrite navigation files");
      }
      for (const auto& scan : c.scans) {
        if (collides(scan)) {
          throw std::invalid_argument(
              "debug snapshot/mailbox must not overwrite scans");
        }
      }
    }
    if (!c.recording.directory.empty()) {
      if (std::filesystem::exists(c.recording.directory)
          && !std::filesystem::is_directory(c.recording.directory)) {
        throw std::invalid_argument("recording directory must be a directory");
      }
      auto collides = [&](const std::filesystem::path& file) {
        return !file.empty()
            && (c.recording.directory == file
                || (std::filesystem::exists(c.recording.directory)
                    && std::filesystem::exists(file)
                    && std::filesystem::equivalent(c.recording.directory,
                                                   file)));
      };
      if (collides(std::filesystem::absolute(path).lexically_normal())
          || collides(c.prior_map) || collides(c.output_map)
          || collides(c.backend) || collides(c.debug_snapshot)
          || collides(c.livox.driver_config)) {
        throw std::invalid_argument(
            "recording directory must not overwrite navigation files");
      }
      for (const auto& scan : c.scans) {
        if (collides(scan)) {
          throw std::invalid_argument(
              "recording directory must not overwrite scans");
        }
      }
    }
    return c;
  }

  core::PointCloudMap readMap(const std::filesystem::path& path) {
    return navigation::readPointMap(path);
  }
  void writeMap(const std::filesystem::path& path,
                const core::PointCloudMap& map) {
    navigation::writePointMap(path, map);
  }

  core::LocalizationInput readScan(const std::filesystem::path& path) {
    std::ifstream file(path);
    if (!file) {
      throw std::runtime_error("cannot open scan: " + path.string());
    }

    core::LocalizationInput input;
    std::string line;
    bool header = false;
    while (std::getline(file, line)) {
      const auto start = line.find_first_not_of(" \t\r");
      if (start == std::string::npos || line[start] == '#') {
        continue;
      }
      std::istringstream row(line);
      std::string type;
      row >> type;
      if (type == "scan" && !header) {
        row >> input.scan.header.stamp_ns >> input.scan.end_ns
            >> input.scan.header.sequence >> input.scan.header.session;
        input.scan.header.frame = core::Frame::kLidar;
        input.scan.complete = true;
        header = true;
      } else if (type == "imu") {
        core::ImuSample m;
        m.header.frame = core::Frame::kBase;
        row >> m.header.stamp_ns >> m.acceleration.x() >> m.acceleration.y()
            >> m.acceleration.z() >> m.angular_velocity.x()
            >> m.angular_velocity.y() >> m.angular_velocity.z();
        input.imu.push_back(m);
      } else if (type == "point") {
        core::LidarPoint p;
        row >> p.position.x() >> p.position.y() >> p.position.z() >> p.intensity
            >> p.offset_ns;
        input.scan.points.push_back(p);
      } else {
        throw std::invalid_argument("unknown/repeated scan record: " + type);
      }
      std::string extra;
      if (!row || (row >> extra)) {
        throw std::invalid_argument("invalid scan record: " + line);
      }
    }
    if (!file.eof() || !header) {
      throw std::invalid_argument("missing/truncated scan header");
    }
    return input;
  }
}  // namespace pure::app
