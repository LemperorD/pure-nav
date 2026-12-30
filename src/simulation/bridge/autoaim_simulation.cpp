#include "autoaim_simulation.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <optional>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "autoaim_common/detector.hpp"
#include "autoaim_common/solver.hpp"
#include "autoaim_common/tracker.hpp"
#include "autoaim_snapshot.hpp"
#include "config/yaml.hpp"
#include "perception/terrain/dynamic_tracker.hpp"
#include "simulation/bridge/vision_pipeline.hpp"

namespace pure::simulation {
  namespace {
    // 5×7 位图字体（大写字母），用于虚拟相机画面的标识文字；每行高位在左。
    constexpr std::uint8_t kFont5x7[26][7] = {
        {0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11}, // A
        {0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E}, // B
        {0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E}, // C
        {0x1E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1E}, // D
        {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F}, // E
        {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10}, // F
        {0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0E}, // G
        {0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11}, // H
        {0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E}, // I
        {0x07, 0x02, 0x02, 0x02, 0x02, 0x12, 0x0C}, // J
        {0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11}, // K
        {0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F}, // L
        {0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11}, // M
        {0x11, 0x11, 0x19, 0x15, 0x13, 0x11, 0x11}, // N
        {0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E}, // O
        {0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10}, // P
        {0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D}, // Q
        {0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11}, // R
        {0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E}, // S
        {0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04}, // T
        {0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E}, // U
        {0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04}, // V
        {0x11, 0x11, 0x11, 0x15, 0x15, 0x15, 0x0A}, // W
        {0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11}, // X
        {0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04}, // Y
        {0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F}, // Z
    };

    void drawText(std::vector<std::uint8_t>& pixels, int width, int height,
                  int x0, int y0, const char* text,
                  std::array<std::uint8_t, 3> color) {
      int x = x0;
      for (const char* cursor = text; *cursor; ++cursor) {
        const char ch = *cursor;
        if (ch == ' ') {
          x += 4;
          continue;
        }
        if (ch < 'A' || ch > 'Z') {
          continue;
        }
        const auto& glyph = kFont5x7[ch - 'A'];
        for (int row = 0; row < 7; ++row) {
          for (int col = 0; col < 5; ++col) {
            if (!(glyph[row] & (1 << (4 - col)))) {
              continue;
            }
            const int px = x + col, py = y0 + row;
            if (px < 0 || py < 0 || px >= width || py >= height) {
              continue;
            }
            auto* p = &pixels[(py * width + px) * 3];
            p[0] = color[0];
            p[1] = color[1];
            p[2] = color[2];
          }
        }
        x += 6;
      }
    }

    // 理想虚拟相机背景：地平线、透视地面网格与一行标识，避免纯黑帧被误判
    // 为“无画面”。背景只使用灰/低饱和色，蓝通道保持很低，不污染颜色检测
    // 的纯蓝目标通道。
    void renderVirtualBackground(std::vector<std::uint8_t>& pixels, int width,
                                 int height, double pitch_rad) {
      const int cx = width / 2;
      constexpr double kFocal = 600.;
      constexpr double kCy = 180.;
      const double horizon = std::clamp(kCy - kFocal * std::tan(pitch_rad),
                                        -2. * height, 3. * height);
      const int horizon_i = static_cast<int>(std::lround(horizon));
      for (int y = 0; y < height; ++y) {
        const double below = static_cast<double>(y) - horizon;
        for (int x = 0; x < width; ++x) {
          std::uint8_t r = 0, g = 0, b = 0;
          if (below < 0.) {
            const double t = std::clamp(-below / std::max(1.0, double(height)),
                                        0., 1.);
            const std::uint8_t v = static_cast<std::uint8_t>(60 + 70 * t);
            r = v;
            g = v;
            b = static_cast<std::uint8_t>(v * .55);
          } else {
            r = 44;
            g = 50;
            b = 38;
            bool line = false;
            for (double d : {8., 14., 22., 32., 44., 58., 74., 92., 112.}) {
              if (std::abs(below - d) < std::max(1.0, d * .07)) {
                line = true;
                break;
              }
            }
            if (!line) {
              const double spread = std::abs(static_cast<double>(x) - cx);
              for (double slope : {0., .35, .75, 1.25, 1.9, 2.7, 3.7}) {
                if (std::abs(spread - slope * below)
                    < std::max(1.5, spread * .05)) {
                  line = true;
                  break;
                }
              }
            }
            if (line) {
              r = 96;
              g = 106;
              b = 74;
            }
          }
          if (y == horizon_i) {
            r = 150;
            g = 158;
            b = 120;
          }
          auto* p = &pixels[(y * width + x) * 3];
          p[0] = r;
          p[1] = g;
          p[2] = b;
        }
      }
      drawText(pixels, width, height, 8, 8, "VIRTUAL CAMERA", {210, 210, 210});
    }

    std::string jsonEscape(const std::string& text) {
      std::string result;
      for (const char c : text) {
        if (c == '"' || c == '\\') {
          result += '\\';
          result += c;
        } else if (c == '\n') {
          result += "\\n";
        } else if (static_cast<unsigned char>(c) < 0x20) {
          result += ' ';
        } else {
          result += c;
        }
      }
      return result;
    }

    double finiteOr(double value, double fallback = 0.0) {
      return std::isfinite(value) ? value : fallback;
    }

    void writeNumbers(std::ostream& out, const core::Vec3d& v) {
      out << '[' << finiteOr(v.x()) << ',' << finiteOr(v.y()) << ','
          << finiteOr(v.z()) << ']';
    }

    void writeQuaternion(std::ostream& out, const core::Quaterniond& q) {
      out << '[' << finiteOr(q.w()) << ',' << finiteOr(q.x()) << ','
          << finiteOr(q.y()) << ',' << finiteOr(q.z()) << ']';
    }

    void writePose(std::ostream& out, const core::Pose3D& pose) {
      out << "{\"position\":";
      writeNumbers(out, pose.position);
      out << ",\"orientation\":";
      writeQuaternion(out, pose.orientation);
      out << '}';
    }
  }  // namespace

  AutoAimSimulationConfig loadAutoAimSimulationConfig(
      const std::filesystem::path& path) {
    namespace cfg = common::config;
    const auto root = cfg::load(path);
    cfg::keys(root,
              {"version",
               "target_offset_m",
               "lateral_amplitude_m",
               "vertical_amplitude_m",
               "period_s",
               "dropout_start_s",
               "dropout_duration_s",
               "target_width_m",
               "target_height_m",
               "lidar_assist",
               "lidar_noise_m",
               "lidar_delay_s",
               "source",
               "pipeline_file",
               "mode",
               "detector",
               "enemy_team",
               "max_frame_age_ms",
               "startup_timeout_s",
               "publish_raw_image",
               "publish_overlay",
               "allow_synthetic_fallback",
               "vehicle_tracker",
               "rune_detector",
               "diagnostic_log"},
              "simulation_autoaim");
    cfg::version(root);
    AutoAimSimulationConfig c;
    const bool vision = root["source"].IsDefined() || root["mode"].IsDefined()
                     || root["detector"].IsDefined()
                     || root["enemy_team"].IsDefined();
    const bool hasLegacyTarget = root["target_offset_m"].IsDefined();
    if (!vision && !hasLegacyTarget) {
      throw std::invalid_argument("target_offset_m needs XYZ");
    }
    if (hasLegacyTarget) {
      const auto offset = root["target_offset_m"];
      if (!offset.IsSequence() || offset.size() != 3) {
        throw std::invalid_argument("target_offset_m needs XYZ");
      }
      for (int i = 0; i < 3; ++i) {
        c.target_offset_m[i] = offset[i].as<double>();
      }
    }
    if (root["lateral_amplitude_m"]) {
      c.lateral_amplitude_m = cfg::number(root, "lateral_amplitude_m", true);
    }
    if (root["vertical_amplitude_m"]) {
      c.vertical_amplitude_m = cfg::number(root, "vertical_amplitude_m", true);
    }
    if (root["period_s"]) {
      c.period_s = cfg::number(root, "period_s");
    }
    if (root["dropout_start_s"]) {
      c.dropout_start_s = cfg::number(root, "dropout_start_s", true);
    }
    if (root["dropout_duration_s"]) {
      c.dropout_duration_s = cfg::number(root, "dropout_duration_s", true);
    }
    if (root["target_width_m"]) {
      c.target_width_m = cfg::number(root, "target_width_m");
    }
    if (root["target_height_m"]) {
      c.target_height_m = cfg::number(root, "target_height_m");
    }
    if (root["lidar_assist"]) {
      c.lidar_assist = cfg::value<bool>(root, "lidar_assist");
    }
    if (root["lidar_noise_m"]) {
      c.lidar_noise_m = cfg::number(root, "lidar_noise_m", true);
    }
    if (root["lidar_delay_s"]) {
      c.lidar_delay_s = cfg::number(root, "lidar_delay_s", true);
    }
    if (vision) {
      c.vision_enabled = true;
      c.source = cfg::value<std::string>(root, "source");
      c.mode = cfg::value<std::string>(root, "mode");
      c.detector = cfg::value<std::string>(root, "detector");
      c.enemy_team = cfg::value<std::string>(root, "enemy_team");
      if (root["max_frame_age_ms"]) {
        c.max_frame_age_ms = cfg::number(root, "max_frame_age_ms");
      }
      if (root["startup_timeout_s"]) {
        c.startup_timeout_s = cfg::number(root, "startup_timeout_s");
      }
      if (root["publish_raw_image"]) {
        c.publish_raw_image = cfg::value<bool>(root, "publish_raw_image");
      }
      if (root["publish_overlay"]) {
        c.publish_overlay = cfg::value<bool>(root, "publish_overlay");
      }
      if (root["allow_synthetic_fallback"]) {
        c.allow_synthetic_fallback = cfg::value<bool>(
            root, "allow_synthetic_fallback");
      }
      VisionOptions options;
      options.source = c.source;
      options.detector = c.detector;
      options.mode = c.mode;
      options.enemy_team = c.enemy_team;
      if (root["vehicle_tracker"]) {
        options.vehicle_tracker = cfg::value<std::string>(root,
                                                          "vehicle_tracker");
      }
      if (root["rune_detector"]) {
        options.rune_detector = cfg::value<std::string>(root, "rune_detector");
      }
      options.publish_raw_image = c.publish_raw_image;
      options.publish_overlay = c.publish_overlay;
      options.max_frame_age_ms = c.max_frame_age_ms;
      options.startup_timeout_s = c.startup_timeout_s;
      options.allow_synthetic_fallback = c.allow_synthetic_fallback;
      validateVisionOptions(options);
    }
    if (root["diagnostic_log"]) {
      c.diagnostic_log = cfg::resolve(
          path, cfg::value<std::string>(root, "diagnostic_log"));
    }
    if (!c.target_offset_m.allFinite() || c.target_offset_m.norm() > 100
        || c.target_offset_m.x() < .5 || c.lateral_amplitude_m < 0
        || c.lateral_amplitude_m > 10 || c.vertical_amplitude_m < 0
        || c.vertical_amplitude_m > 10 || c.period_s < 1 || c.period_s > 300
        || c.dropout_start_s < 0 || c.dropout_start_s > 86400
        || c.dropout_duration_s < 0 || c.dropout_duration_s > 86400
        || c.target_width_m <= 0 || c.target_width_m > 1
        || c.target_height_m <= 0 || c.target_height_m > 1
        || c.lidar_noise_m < 0 || c.lidar_noise_m > 1 || c.lidar_delay_s < 0
        || c.lidar_delay_s > 1) {
      throw std::invalid_argument(
          "invalid autoaim simulation target or timing");
    }
    return c;
  }

  struct AutoAimSimulation::Impl {
    AutoAimSimulationConfig config;
    GazeboSim& sim;
    std::filesystem::path snapshot;
    std::unique_ptr<core::IAutoAimProduct> detector, tracker, solver;
    std::unique_ptr<VisionPipeline> vision;
    bool vision_mode{false};
    core::AutoAimMode vision_aim_mode{core::AutoAimMode::kVehicle};
    std::ofstream log;
    core::AutoAimInput input;
    core::DetectionFrame detections;
    core::TargetPrediction prediction;
    core::AimSolution solution;
    core::TargetState target_state;
    core::Pose3D origin;
    core::Vec3d target{core::Vec3d::Zero()};
    perception::DynamicTracker lidar_tracker;
    std::deque<std::pair<core::Timestamp, std::vector<core::DynamicObstacle>>>
        lidar_history;
    std::mt19937 random{20261217U};
    core::RobotCapability lidar_robot;
    ui::AutoAimSimulationTruth truth_info;
    ui::AutoAimDiagnostics diagnostics;
    double start_time, last_publish{-1}, error{0};
    std::size_t valid{0};
    std::optional<std::uint64_t> last_image_sequence;
    bool have_processed_frame{false};
    std::optional<double> camera_world_yaw;
    double camera_pitch{0};
    std::size_t low_brightness_streak{0};
    std::size_t log_lines_since_flush{0};
    bool low_brightness_warned{false};
    bool startup_timeout_logged{false};
    std::chrono::steady_clock::time_point startup_clock{
        std::chrono::steady_clock::now()};
    Impl(AutoAimSimulationConfig c, GazeboSim& s, std::filesystem::path p)
        : config(c),
          sim(s),
          snapshot(std::move(p)),
          origin(s.state().pose),
          start_time(s.state().time_s) {
      diagnostics.vision_source = config.vision_enabled || sim.rendersSensors()
                                    ? "rendered"
                                    : "synthetic";
      diagnostics.detector = config.detector;
      diagnostics.enemy_team = config.enemy_team;
      if (config.vision_enabled) {
        if (config.source != "rendered") {
          throw std::invalid_argument(
              "rendered vision requires source: rendered; use legacy "
              "autoaim.yaml for synthetic camera experiments");
        }
        if (!sim.rendersSensors()) {
          throw std::runtime_error(
              "rendered vision requires render_sensors: true and a working "
              "Ogre2/EGL environment; synthetic fallback is forbidden");
        }
        VisionOptions options;
        options.source = config.source;
        options.detector = config.detector;
        options.mode = config.mode;
        options.enemy_team = config.enemy_team;
        options.publish_raw_image = config.publish_raw_image;
        options.publish_overlay = config.publish_overlay;
        options.max_frame_age_ms = config.max_frame_age_ms;
        options.startup_timeout_s = config.startup_timeout_s;
        options.allow_synthetic_fallback = config.allow_synthetic_fallback;
        vision = std::make_unique<VisionPipeline>(options);
        vision->init();
        vision_mode = true;
        vision_aim_mode = parseVisionMode(config.mode);
        input.mode = vision_aim_mode;
        // Only the geometric solver is shared with the legacy pipeline.
        solver = autoaim::makeSolverFactoryFor("gimbal")->createTypedProduct();
        solver->init();
      } else {
        lidar_robot.configured = true;
        lidar_robot.length_m = .5;
        lidar_robot.width_m = .4;
        lidar_robot.height_m = .3;
        lidar_robot.safety_margin_m = .1;
        lidar_robot.max_speed_mps = .8;
        lidar_robot.max_yaw_rate_rps = 1.;
        lidar_robot.max_uphill_rad = .15;
        lidar_robot.max_downhill_rad = .15;
        lidar_robot.max_cross_slope_rad = .15;
        lidar_robot.max_step_up_m = .05;
        lidar_robot.max_drop_down_m = .05;
        detector = autoaim::makeDetectorFactoryFor("color_detector")
                       ->createTypedProduct();
        tracker = autoaim::makeTrackerFactoryFor("constant_velocity")
                      ->createTypedProduct();
        solver = autoaim::makeSolverFactoryFor("gimbal")->createTypedProduct();
        detector->init();
        tracker->init();
        solver->init();
      }
      input.camera.calibrated = true;
      input.camera.intrinsics << 600, 0, 320, 0, 600, 180, 0, 0, 1;
      // optical x-right/y-down/z-forward -> gimbal x-forward/y-left/z-up.
      Eigen::Matrix3d rotation;
      rotation << 0, 0, 1, -1, 0, 0, 0, -1, 0;
      input.camera.camera_in_gimbal.orientation = core::Quaterniond(rotation);
      input.image.width = 640;
      input.image.height = 360;
      input.image.stride_bytes = 640 * 3;
      input.image.format = core::PixelFormat::kRgb8;
      input.image.pixels.resize(640 * 360 * 3);
      if (!config.diagnostic_log.empty()) {
        if (!config.diagnostic_log.parent_path().empty()) {
          std::filesystem::create_directories(
              config.diagnostic_log.parent_path());
        }
        log.open(config.diagnostic_log, std::ios::trunc);
        if (!log) {
          throw std::runtime_error("cannot open autoaim diagnostic log: "
                                   + config.diagnostic_log.string());
        }
      }
    }

    void updateBrightness(const core::Image& image, bool is_new_frame) {
      if (image.width == 0 || image.height == 0 || image.pixels.empty()) {
        diagnostics.brightness_p99 = 0.0;
        diagnostics.brightness_std = 0.0;
        return;
      }
      std::array<std::uint64_t, 256> histogram{};
      const std::size_t channels = image.format == core::PixelFormat::kMono8
                                     ? 1
                                     : 3;
      const std::uint32_t stride = image.stride_bytes >= image.width * channels
                                     ? image.stride_bytes
                                     : image.width * channels;
      double sum = 0.0, sum_sq = 0.0;
      std::uint64_t count = 0;
      for (std::uint32_t y = 0; y < image.height; ++y) {
        const std::size_t row = static_cast<std::size_t>(y) * stride;
        if (row + static_cast<std::size_t>(image.width) * channels
            > image.pixels.size()) {
          break;
        }
        for (std::uint32_t x = 0; x < image.width; ++x) {
          const std::size_t offset = row
                                   + static_cast<std::size_t>(x) * channels;
          double luma = 0.0;
          if (channels == 1) {
            luma = image.pixels[offset];
          } else {
            luma = 0.299 * image.pixels[offset]
                 + 0.587 * image.pixels[offset + 1]
                 + 0.114 * image.pixels[offset + 2];
          }
          const int bin = std::clamp(static_cast<int>(std::lround(luma)), 0,
                                     255);
          ++histogram[static_cast<std::size_t>(bin)];
          sum += luma;
          sum_sq += luma * luma;
          ++count;
        }
      }
      if (count == 0) {
        return;
      }
      const double mean = sum / static_cast<double>(count);
      diagnostics.brightness_std = std::sqrt(
          std::max(0.0, sum_sq / static_cast<double>(count) - mean * mean));
      const std::uint64_t target_index = static_cast<std::uint64_t>(
          std::floor(0.99 * static_cast<double>(count - 1)));
      std::uint64_t cumulative = 0;
      int p99 = 0;
      for (int bin = 0; bin < 256; ++bin) {
        cumulative += histogram[static_cast<std::size_t>(bin)];
        if (cumulative > target_index) {
          p99 = bin;
          break;
        }
      }
      diagnostics.brightness_p99 = p99;
      if (is_new_frame) {
        if (p99 < 8) {
          ++low_brightness_streak;
          diagnostics.low_brightness_frames = low_brightness_streak;
          if (low_brightness_streak >= 30) {
            diagnostics.low_brightness_warning = true;
            if (!low_brightness_warned) {
              low_brightness_warned = true;
              std::cerr
                  << "simulation autoaim: suspected black frames: "
                  << low_brightness_streak
                  << " consecutive valid frames with brightness_p99 < 8\n";
            }
          }
        } else {
          low_brightness_streak = 0;
          diagnostics.low_brightness_frames = 0;
        }
      }
    }

    void checkStartupTimeout() {
      if (diagnostics.received_frames > 0 || diagnostics.startup_timeout) {
        return;
      }
      const double elapsed = std::chrono::duration<double>(
                                 std::chrono::steady_clock::now()
                                 - startup_clock)
                                 .count();
      if (elapsed < config.startup_timeout_s) {
        return;
      }
      diagnostics.startup_timeout = true;
      std::ostringstream message;
      message << "rendered camera first frame timeout after " << elapsed
              << " s; world=" << sim.config().world.string()
              << " model=" << sim.config().model
              << " camera_link=front_industrial_camera"
              << " topic=/world/" << sim.config().world.stem() << "/model/"
              << sim.config().model
              << "/link/front_industrial_camera/sensor/"
                 "front_industrial_camera/image"
              << " renderer=ogre2 resources="
#ifdef PURE_NAV_GUGANAV_MODELS
              << PURE_NAV_GUGANAV_MODELS;
#else
              << "assets/simulation/models";
#endif
      diagnostics.last_error = message.str();
      if (!startup_timeout_logged) {
        startup_timeout_logged = true;
        std::cerr << "simulation autoaim: " << message.str() << '\n';
      }
    }

    void writeLogLine(const core::DataHeader& header,
                      const core::SimulationState& truth,
                      const RobotControlState& feedback, bool duplicate,
                      bool camera_available) {
      if (!log.is_open()) {
        return;
      }
      std::ostringstream out;
      out << std::setprecision(10);
      out << "{\"stamp_ns\":" << header.stamp_ns
          << ",\"sequence\":" << header.sequence
          << ",\"image_sequence\":" << input.image.header.sequence
          << ",\"image_stamp_ns\":" << input.image.header.stamp_ns
          << ",\"sim_time_s\":" << finiteOr(truth.time_s)
          << ",\"duplicate\":" << (duplicate ? "true" : "false")
          << ",\"source\":\"" << diagnostics.vision_source << "\""
          << ",\"mode\":" << static_cast<int>(vision_aim_mode)
          << ",\"mode_name\":\"" << jsonEscape(config.mode) << "\""
          << ",\"detector\":\"" << jsonEscape(config.detector) << "\""
          << ",\"enemy_team\":\"" << jsonEscape(config.enemy_team) << "\""
          << ",\"camera_available\":" << (camera_available ? "true" : "false")
          << ",\"brightness_p99\":";
      out << finiteOr(diagnostics.brightness_p99);
      out << ",\"brightness_std\":" << finiteOr(diagnostics.brightness_std)
          << ",\"low_brightness_frames\":" << diagnostics.low_brightness_frames
          << ",\"low_brightness_warning\":"
          << (diagnostics.low_brightness_warning ? "true" : "false")
          << ",\"startup_timeout\":"
          << (diagnostics.startup_timeout ? "true" : "false")
          << ",\"last_error\":\"" << jsonEscape(diagnostics.last_error) << "\""
          << ",\"image_size\":[" << input.image.width << ','
          << input.image.height << ']' << ",\"intrinsics\":["
          << finiteOr(input.camera.intrinsics(0, 0)) << ','
          << finiteOr(input.camera.intrinsics(1, 1)) << ','
          << finiteOr(input.camera.intrinsics(0, 2)) << ','
          << finiteOr(input.camera.intrinsics(1, 2)) << ']'
          << ",\"observer\":{\"yaw\":" << finiteOr(input.observer.gimbal.yaw)
          << ",\"pitch\":" << finiteOr(input.observer.gimbal.pitch)
          << ",\"base_pose\":";
      writePose(out, input.observer.base_pose);
      out << "},\"camera_pose\":";
      bool have_camera = false;
      for (const auto& frame : feedback.frames) {
        if (frame.first == "camera") {
          writePose(out, frame.second);
          have_camera = true;
          break;
        }
      }
      if (!have_camera) {
        out << "{\"position\":[0,0,0],\"orientation\":[1,0,0,0]}";
      }
      out << ",\"detection_status\":" << static_cast<int>(detections.status)
          << ",\"detections\":[";
      for (std::size_t i = 0;
           i < std::min<std::size_t>(64, detections.detections.size()); ++i) {
        if (i) {
          out << ',';
        }
        const auto& d = detections.detections[i];
        out << "{\"class_id\":" << d.class_id << ",\"color_id\":" << d.color_id
            << ",\"kind\":" << static_cast<int>(d.kind)
            << ",\"confidence\":" << finiteOr(d.confidence) << ",\"box\":["
            << finiteOr(d.bounding_box.x) << ',' << finiteOr(d.bounding_box.y)
            << ',' << finiteOr(d.bounding_box.width) << ','
            << finiteOr(d.bounding_box.height) << "],\"keypoints\":[";
        for (std::size_t k = 0; k < d.keypoints.size(); ++k) {
          if (k) {
            out << ',';
          }
          out << '[' << finiteOr(d.keypoints[k].x) << ','
              << finiteOr(d.keypoints[k].y) << ']';
        }
        out << "]}";
      }
      out << "],\"prediction\":{\"stamp_ns\":" << prediction.header.stamp_ns
          << ",\"track_id\":" << prediction.track_id
          << ",\"tracking\":" << static_cast<int>(prediction.tracking)
          << ",\"confidence\":" << finiteOr(prediction.confidence)
          << ",\"valid_until_ns\":" << prediction.valid_until_ns
          << ",\"points\":[";
      for (std::size_t i = 0;
           i < std::min<std::size_t>(201, prediction.points.size()); ++i) {
        if (i) {
          out << ',';
        }
        out << '[' << prediction.points[i].stamp_ns << ',';
        writeNumbers(out, prediction.points[i].pose.position);
        out << ']';
      }
      out << "]},\"solution\":{\"stamp_ns\":" << solution.header.stamp_ns
          << ",\"status\":" << static_cast<int>(solution.status)
          << ",\"track_id\":" << solution.track_id
          << ",\"valid_until_ns\":" << solution.valid_until_ns
          << ",\"yaw\":" << finiteOr(solution.yaw_rad)
          << ",\"pitch\":" << finiteOr(solution.pitch_rad) << '}'
          << ",\"target\":{\"track_id\":" << target_state.track_id
          << ",\"tracking\":" << static_cast<int>(target_state.tracking)
          << ",\"confidence\":" << finiteOr(target_state.confidence)
          << ",\"pose\":";
      writePose(out, target_state.pose);
      out << ",\"velocity\":";
      writeNumbers(out, target_state.velocity);
      if (target_state.vehicle) {
        const auto& vehicle = *target_state.vehicle;
        out << ",\"vehicle\":{\"center\":";
        writeNumbers(out, vehicle.center_position);
        out << ",\"linear_velocity\":";
        writeNumbers(out, vehicle.linear_velocity);
        out << ",\"yaw_rad\":" << finiteOr(vehicle.yaw_rad)
            << ",\"yaw_rate_rps\":" << finiteOr(vehicle.yaw_rate_rps)
            << ",\"observed_face_mask\":"
            << static_cast<int>(vehicle.observed_face_mask)
            << ",\"selected_face_index\":" << vehicle.selected_face_index
            << ",\"radii_m\":[" << finiteOr(vehicle.geometry.radii_m[0]) << ','
            << finiteOr(vehicle.geometry.radii_m[1])
            << "],\"height_difference_m\":"
            << finiteOr(vehicle.geometry.height_difference_m) << "}";
      }
      if (target_state.outpost) {
        const auto& outpost = *target_state.outpost;
        out << ",\"outpost\":{\"center\":";
        writeNumbers(out, outpost.center_position);
        out << ",\"radius_m\":" << finiteOr(outpost.radius_m)
            << ",\"phase_rad\":" << finiteOr(outpost.phase_rad)
            << ",\"angular_speed_rps\":" << finiteOr(outpost.angular_speed_rps)
            << ",\"observed_face_mask\":"
            << static_cast<int>(outpost.observed_face_mask) << ",\"armor_z\":[";
        for (int i = 0; i < 3; ++i) {
          if (i) {
            out << ',';
          }
          out << finiteOr(outpost.armors[i].pose.position.z());
        }
        out << "]}";
      }
      if (target_state.rune) {
        const auto& rune = *target_state.rune;
        out << ",\"rune\":{\"large\":" << (rune.large ? "true" : "false")
            << ",\"center\":";
        writeNumbers(out, rune.center_position);
        out << ",\"plane_normal\":";
        writeNumbers(out, rune.plane_normal);
        out << ",\"radius_m\":" << finiteOr(rune.radius_m)
            << ",\"phase_rad\":" << finiteOr(rune.phase_rad)
            << ",\"angular_speed_rps\":" << finiteOr(rune.angular_speed_rps)
            << ",\"fit_rms_rad\":" << finiteOr(rune.fit_rms_rad)
            << ",\"motion_ready\":" << (rune.motion_ready ? "true" : "false")
            << ",\"horizon_s\":" << finiteOr(rune.horizon_s)
            << ",\"predicted_position\":";
        writeNumbers(out, rune.predicted_position);
        out << '}';
      }
      out << "},\"rotors\":[";
      const auto rotors = sim.rotorFeedback();
      for (std::size_t i = 0; i < rotors.size(); ++i) {
        if (i) {
          out << ',';
        }
        const auto& rotor = rotors[i];
        out << "{\"mode\":" << static_cast<int>(rotor.mode)
            << ",\"model_name\":\"" << jsonEscape(rotor.model_name) << "\""
            << ",\"joint_name\":\"" << jsonEscape(rotor.joint_name) << "\""
            << ",\"simulation_time_s\":" << finiteOr(rotor.simulation_time_s)
            << ",\"theoretical_angle_rad\":"
            << finiteOr(rotor.theoretical_angle_rad)
            << ",\"measured_angle_rad\":" << finiteOr(rotor.measured_angle_rad)
            << ",\"theoretical_velocity_radps\":"
            << finiteOr(rotor.theoretical_velocity_radps)
            << ",\"measured_velocity_radps\":"
            << finiteOr(rotor.measured_velocity_radps)
            << ",\"phase_error_rad\":" << finiteOr(rotor.phase_error_rad)
            << ",\"links\":[";
        for (std::size_t j = 0; j < rotor.links.size(); ++j) {
          if (j) {
            out << ',';
          }
          out << "{\"name\":\"" << jsonEscape(rotor.links[j].name)
              << "\",\"pose\":";
          writePose(out, rotor.links[j].pose);
          out << '}';
        }
        out << "]}";
      }
      out << "],\"actors\":[";
      const auto actors = sim.actorTruth();
      for (std::size_t i = 0; i < actors.size(); ++i) {
        if (i) {
          out << ',';
        }
        const auto& actor = actors[i];
        out << "{\"actor_id\":" << actor.actor_id << ",\"model_name\":\""
            << jsonEscape(actor.model_name)
            << "\",\"sim_time_s\":" << finiteOr(actor.simulation_time_s)
            << ",\"pose\":";
        writePose(out, actor.pose);
        out << ",\"linear_velocity\":";
        writeNumbers(out, actor.linear_velocity);
        out << ",\"angular_velocity\":";
        writeNumbers(out, actor.angular_velocity);
        out << '}';
      }
      out << "]}\n";
      log << out.str();
      if (++log_lines_since_flush >= 25) {
        log.flush();
        log_lines_since_flush = 0;
      }
    }

    void publish(double processing_ms, double detection_ms) {
      try {
        ui::writeAutoAimSnapshot(
            snapshot, input, detections, prediction, solution, processing_ms,
            detection_ms, true, sim.rendersSensors(),
            sim.rendersSensors() ? nullptr : &truth_info, &diagnostics);
      } catch (const std::exception& e) {
        std::cerr << "simulation autoaim snapshot: " << e.what() << '\n';
      }
    }
  };
  AutoAimSimulation::AutoAimSimulation(AutoAimSimulationConfig config,
                                       GazeboSim& sim,
                                       std::filesystem::path snapshot)
      : impl_(std::make_unique<Impl>(config, sim, std::move(snapshot))) {
  }
  AutoAimSimulation::~AutoAimSimulation() = default;
  void AutoAimSimulation::update(const core::DataHeader& header) {
    auto& p = *impl_;
    const auto started = std::chrono::steady_clock::now();
    const auto truth = p.sim.state();
    const auto feedback = p.sim.controlState();
    const double t = truth.time_s - p.start_time;
    p.checkStartupTimeout();
    auto& input = p.input;
    input.lidar_obstacles.clear();
    if (!p.vision_mode) {
      const double phase = 2 * std::acos(-1.) * t / p.config.period_s;
      core::Vec3d offset = p.config.target_offset_m;
      offset.y() += p.config.lateral_amplitude_m * std::sin(phase);
      offset.z() += p.config.vertical_amplitude_m * std::sin(phase * .7);
      p.target = p.origin.position + p.origin.orientation * offset;
      p.truth_info.target_position = p.target;
      p.truth_info.time_s = t;
      // 渲染模式的目标是场景中的实体车，不能用虚拟目标真值伪造雷达航迹。
      if (p.config.lidar_assist && !p.sim.rendersSensors()) {
        core::TerrainInput lidar;
        lidar.state.header = header;
        lidar.state.header.frame = core::Frame::kMap;
        lidar.state.state = core::LocalizationState::kTracking;
        lidar.state.pose = truth.pose;
        lidar.state.valid_until_ns = header.stamp_ns + 300000000;
        lidar.robot = p.lidar_robot;
        lidar.registered_scan.header = lidar.state.header;
        lidar.registered_scan.complete = true;
        std::normal_distribution<double> noise(
            0., p.config.lidar_noise_m > 0 ? p.config.lidar_noise_m : 1.);
        const auto sample_noise = [&] {
          return p.config.lidar_noise_m > 0 ? noise(p.random) : 0.;
        };
        for (int ix = -1; ix <= 1; ++ix) {
          for (int iy = -1; iy <= 1; ++iy) {
            core::LidarPoint point;
            point.position = (p.target
                              + core::Vec3d(ix * .04 + sample_noise(),
                                            iy * .04 + sample_noise(),
                                            sample_noise()))
                                 .cast<float>();
            point.intensity = 100.f;
            lidar.registered_scan.points.push_back(point);
          }
        }
        auto obstacles = p.lidar_tracker.update(lidar);
        p.lidar_history.emplace_back(header.stamp_ns, std::move(obstacles));
        const auto keep_since = header.stamp_ns - 2000000000LL;
        while (!p.lidar_history.empty()
               && p.lidar_history.front().first < keep_since) {
          p.lidar_history.pop_front();
        }
        const auto delayed = std::max<core::Timestamp>(
            0,
            header.stamp_ns
                - static_cast<core::Timestamp>(p.config.lidar_delay_s * 1e9));
        for (const auto& entry : p.lidar_history) {
          if (entry.first <= delayed) {
            input.lidar_obstacles = entry.second;
          }
        }
      }
    }
    input.image.header = header;
    input.image.header.frame = core::Frame::kCamera;
    input.mode = p.vision_mode ? p.vision_aim_mode
                               : core::AutoAimMode::kVehicle;
    input.observer.header = header;
    input.observer.base_pose = truth.pose;
    input.observer.status = core::DataStatus::kValid;
    input.observer.gimbal.header = header;
    input.observer.gimbal.header.frame = core::Frame::kBase;
    input.observer.gimbal.status = core::DataStatus::kValid;
    input.observer.gimbal.yaw = feedback.gimbal_yaw_rad;
    input.observer.gimbal.pitch = feedback.gimbal_pitch_rad;
    const core::Quaterniond gimbal_rotation =
        Eigen::AngleAxisd(feedback.gimbal_yaw_rad, core::Vec3d::UnitZ())
        * Eigen::AngleAxisd(feedback.gimbal_pitch_rad, core::Vec3d::UnitY());
    core::Vec3d in_base = core::Vec3d::Zero();
    if (!p.vision_mode) {
      in_base = truth.pose.orientation.conjugate()
              * (p.target - truth.pose.position);
      const core::Vec3d optical =
          input.camera.camera_in_gimbal.orientation.conjugate()
          * (gimbal_rotation.conjugate() * in_base);
      const bool optical_valid = optical.z() > .1;
      const double target_u = optical_valid
                                ? 320 + 600 * optical.x() / optical.z()
                                : 0.;
      const double target_v = optical_valid
                                ? 180 + 600 * optical.y() / optical.z()
                                : 0.;
      p.truth_info.target_image_point = {target_u, target_v};
      p.truth_info.target_image_valid = optical_valid
                                     && !p.sim.rendersSensors();
      // 理想虚拟相机画非纯黑背景，避免黑帧被误认为无画面；渲染模式下该缓冲
      // 随后被真实 Gazebo 相机帧覆盖。
      if (!p.sim.rendersSensors()) {
        renderVirtualBackground(
            input.image.pixels, static_cast<int>(input.image.width),
            static_cast<int>(input.image.height), feedback.gimbal_pitch_rad);
      } else {
        std::fill(input.image.pixels.begin(), input.image.pixels.end(), 0);
      }
      const bool dropout = p.config.dropout_duration_s > 0
                        && t >= p.config.dropout_start_s
                        && t < p.config.dropout_start_s
                                   + p.config.dropout_duration_s;
      if (!p.sim.rendersSensors() && optical_valid && !dropout) {
        const double u = target_u, v = target_v;
        const double w = 600 * p.config.target_width_m / optical.z(),
                     h = 600 * p.config.target_height_m / optical.z();
        if (u - w / 2 >= 0 && u + w / 2 < 640 && v - h / 2 >= 0
            && v + h / 2 < 360) {
          for (int y = std::ceil(v - h / 2); y < std::ceil(v + h / 2); ++y) {
            for (int x = std::ceil(u - w / 2); x < std::ceil(u + w / 2); ++x) {
              auto* pixel = &input.image.pixels[(y * 640 + x) * 3];
              pixel[0] = 0;
              pixel[1] = 0;
              pixel[2] = 255;
            }
          }
        }
      }
    }
    bool duplicate = false;
    bool camera_available = false;
    if (p.sim.rendersSensors()) {
      // A missing rendered frame is unavailable input, never a virtual target
      // masquerading as a Gazebo camera image.
      const auto camera = p.sim.camera(header);
      if (!camera) {
        p.diagnostics.camera_available = false;
        if (p.diagnostics.received_frames > 0) {
          ++p.diagnostics.stale_frames;
        } else {
          ++p.diagnostics.rejected_frames;
        }
        p.diagnostics.last_error = "rendered camera frame unavailable";
        p.checkStartupTimeout();
        input.image = {};
        p.detections = {};
        p.prediction = {};
        p.solution = {};
        input.image.header = header;
        input.image.header.frame = core::Frame::kCamera;
        p.sim.setGimbal(feedback.gimbal_yaw_rad, feedback.gimbal_pitch_rad);
        p.writeLogLine(header, truth, feedback, false, false);
        p.publish(0, 0);
        return;
      }
      camera_available = true;
      p.diagnostics.camera_available = true;
      duplicate = p.last_image_sequence
               && *p.last_image_sequence == camera->header.sequence;
      if (duplicate) {
        ++p.diagnostics.duplicate_frames;
      } else {
        p.last_image_sequence = camera->header.sequence;
        ++p.diagnostics.received_frames;
      }
      input.image = *camera;
      // Tracker validInput requires exact exposure-time synchronization between
      // image, observer and gimbal feedback headers.
      input.observer.header.stamp_ns = input.image.header.stamp_ns;
      input.observer.header.sequence = input.image.header.sequence;
      input.observer.header.session = input.image.header.session;
      input.observer.gimbal.header.stamp_ns = input.image.header.stamp_ns;
      input.observer.gimbal.header.sequence = input.image.header.sequence;
      input.observer.gimbal.header.session = input.image.header.session;
      const double focal = input.image.width
                         / (2.0
                            * std::tan(p.sim.cameraHorizontalFovRad() / 2.0));
      input.camera.intrinsics << focal, 0, input.image.width / 2., 0, focal,
          input.image.height / 2., 0, 0, 1;
      // The geometric solver's zero offset is at the physical pitch pivot,
      // not the chassis origin.
      for (const auto& frame : feedback.frames) {
        if (frame.first == "gimbal_pitch") {
          input.observer.base_pose.position = frame.second.position;
        }
      }
      for (const auto& frame : feedback.frames) {
        if (frame.first != "camera") {
          continue;
        }
        const auto base_from_world = truth.pose.orientation.conjugate();
        input.camera.camera_in_gimbal.position =
            gimbal_rotation.conjugate()
            * (base_from_world
               * (frame.second.position - input.observer.base_pose.position));
        input.camera.camera_in_gimbal.orientation = gimbal_rotation.conjugate()
                                                  * base_from_world
                                                  * frame.second.orientation;
      }
      p.updateBrightness(input.image, !duplicate);
    } else {
      p.updateBrightness(input.image, true);
    }
    const bool skip_inference = p.vision_mode && duplicate
                             && p.have_processed_frame;
    if (p.vision_mode) {
      if (!skip_inference) {
        const auto result = p.vision->process(input, header.stamp_ns);
        p.detections = result.detections;
        p.prediction = result.prediction;
        p.target_state = result.target;
        p.have_processed_frame = true;
        if (!result.last_error.empty()) {
          p.diagnostics.last_error = result.last_error;
        }
      }
    } else {
      p.detections =
          dynamic_cast<core::IDetector&>(*p.detector).detect(input.image);
      const auto detected = std::chrono::steady_clock::now();
      dynamic_cast<core::ITracker&>(*p.tracker).track(input, p.detections);
      auto& solver = dynamic_cast<core::IAimSolver&>(*p.solver);
      p.prediction = dynamic_cast<core::ITracker&>(*p.tracker)
                         .predict(solver.predictionRequest(header.stamp_ns));
      p.solution = solver.solve(p.prediction, input.observer, header.stamp_ns);
      (void)detected;
    }
    auto& solver = dynamic_cast<core::IAimSolver&>(*p.solver);
    if (p.vision_mode && !skip_inference) {
      p.solution = solver.solve(p.prediction, input.observer, header.stamp_ns);
    }
    if (p.solution.status == core::DataStatus::kValid
        && p.solution.valid_until_ns > header.stamp_ns) {
      // 解算 pitch 为仰角；Gazebo +Y 关节正向是低头。
      if (p.vision_mode) {
        // 同一曝光帧只转换一次。重复帧期间保持世界视轴，避免叠加底盘自旋。
        if (!skip_inference || !p.camera_world_yaw) {
          const auto forward = truth.pose.orientation * core::Vec3d::UnitX();
          p.camera_world_yaw = std::atan2(forward.y(), forward.x())
                             + p.solution.yaw_rad;
          p.camera_pitch = -p.solution.pitch_rad;
        }
        p.sim.setGimbalWorldYawHold(*p.camera_world_yaw, p.camera_pitch, 12.0);
      } else {
        p.sim.setGimbal(p.solution.yaw_rad, -p.solution.pitch_rad);
      }
      ++p.valid;
    } else if (p.vision_mode) {
      // 目标丢失时仅保持观察方向，不延长解算有效期。
      if (!p.camera_world_yaw) {
        const auto forward = truth.pose.orientation * core::Vec3d::UnitX();
        p.camera_world_yaw = std::atan2(forward.y(), forward.x())
                           + feedback.gimbal_yaw_rad;
        p.camera_pitch = feedback.gimbal_pitch_rad;
      }
      p.sim.setGimbalWorldYawHold(*p.camera_world_yaw, p.camera_pitch, 12.0);
    } else {
      p.sim.setGimbal(feedback.gimbal_yaw_rad, feedback.gimbal_pitch_rad);
    }
    if (p.sim.rendersSensors() || p.vision_mode) {
      p.error = -1;
      if (!p.detections.detections.empty()) {
        const auto& box = p.detections.detections.front().bounding_box;
        p.error = std::hypot(
            std::atan((box.x + box.width * .5 - input.camera.intrinsics(0, 2))
                      / input.camera.intrinsics(0, 0)),
            std::atan((box.y + box.height * .5 - input.camera.intrinsics(1, 2))
                      / input.camera.intrinsics(1, 1)));
      }
    } else {
      p.error = std::hypot(std::remainder(std::atan2(in_base.y(), in_base.x())
                                              - feedback.gimbal_yaw_rad,
                                          2 * std::acos(-1.)),
                           std::atan2(in_base.z(), in_base.head<2>().norm())
                               + feedback.gimbal_pitch_rad);
    }
    p.truth_info.angular_error_rad = p.error;
    p.writeLogLine(header, truth, feedback, duplicate, camera_available);
    if (p.last_publish < 0 || t - p.last_publish >= .10 - 1e-9) {
      p.last_publish = t;
      const auto finished = std::chrono::steady_clock::now();
      p.publish(
          std::chrono::duration<double, std::milli>(finished - started).count(),
          std::chrono::duration<double, std::milli>(finished - started)
              .count());
    }
  }
  void AutoAimSimulation::stop(const core::DataHeader& header) {
    auto& p = *impl_;
    p.input.image.header = header;
    p.input.observer.status = core::DataStatus::kUnavailable;
    p.input.lidar_obstacles.clear();
    p.truth_info = {};
    p.detections = {};
    p.prediction = {};
    p.solution = {};
    p.publish(0, 0);
    if (p.log.is_open()) {
      p.log.flush();
    }
    const auto f = p.sim.controlState();
    p.sim.setGimbal(f.gimbal_yaw_rad, f.gimbal_pitch_rad);
  }
  std::size_t AutoAimSimulation::validSolutions() const {
    return impl_->valid;
  }
  double AutoAimSimulation::angularError() const {
    return impl_->error;
  }
}  // namespace pure::simulation
