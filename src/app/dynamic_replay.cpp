#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include "app_common/app_options.hpp"
#include "perception/terrain/dynamic_pipeline.hpp"

#ifndef PURE_NAV_DYNAMIC_TRACKER_CONFIG
#define PURE_NAV_DYNAMIC_TRACKER_CONFIG "config/perception/dynamic_tracker.yaml"
#endif

namespace {
  using pure::core::Frame;
  using pure::core::LocalizationState;
  using pure::core::TerrainInput;

  struct ReplayOptions {
    std::filesystem::path capture;
    std::filesystem::path output;
    std::filesystem::path tracker_config{PURE_NAV_DYNAMIC_TRACKER_CONFIG};
    std::filesystem::path m_detector_config;
    std::vector<std::string> variants{"L0", "C0", "C1", "R0", "R1", "R2", "H0"};
    bool help{false};
  };

  struct FrameRecord {
    std::size_t frame_index{0};
    double sim_time_s{0.0};
    TerrainInput input;
  };

  struct VariantSpec {
    std::string name;
    pure::perception::ConfirmationMode confirmation;
    pure::perception::MotionSegmentationMode segmentation;
    bool static_support;
  };

  ReplayOptions loadOptions(int argc, char** argv);
  std::vector<FrameRecord> loadCapture(const std::filesystem::path& directory);
  VariantSpec parseVariant(const std::string& name);
  void writeVariant(const VariantSpec& spec,
                    const std::vector<FrameRecord>& records,
                    const pure::perception::DynamicTrackerOptions& base_options,
                    const std::filesystem::path& output,
                    const std::filesystem::path& m_detector_config,
                    std::ostringstream& summary);
}  // namespace

int main(int argc, char** argv) {
  try {
    const auto options = loadOptions(argc, argv);
    if (options.help) {
      return 0;
    }
    pure::app::configureAppLogging("dynamic_replay");
    const auto base_options = pure::perception::loadDynamicTrackerOptions(
        options.tracker_config);
    const auto records = loadCapture(options.capture);
    std::filesystem::create_directories(options.output);
    std::ostringstream summary;
    summary << std::fixed << std::setprecision(9) << "{\"variants\":{";
    for (const auto& name : options.variants) {
      const auto spec = parseVariant(name);
      writeVariant(spec, records, base_options, options.output,
                   options.m_detector_config, summary);
      PN_LOG_INFO("dynamic_replay", "replayed ", spec.name, " on ",
                  records.size(), " frames");
    }
    summary << "},\"frames\":" << records.size() << "}\n";
    std::ofstream file(options.output / "summary.json", std::ios::trunc);
    file << summary.str();
    std::cout << summary.str();
    return 0;
  } catch (const std::exception& error) {
    PN_LOG_ERROR("dynamic_replay", error.what());
    return 1;
  }
}

namespace {

  std::vector<std::string> splitCsv(const std::string& line) {
    std::vector<std::string> fields;
    std::string value;
    std::istringstream stream(line);
    while (std::getline(stream, value, ',')) {
      fields.push_back(value);
    }
    if (!line.empty() && line.back() == ',') {
      fields.emplace_back();
    }
    return fields;
  }

  std::unordered_map<std::string, std::size_t> readHeader(
      std::ifstream& file, std::string& header_line) {
    if (!std::getline(file, header_line)) {
      throw std::runtime_error("capture frames.csv is empty");
    }
    const auto columns = splitCsv(header_line);
    std::unordered_map<std::string, std::size_t> index;
    for (std::size_t i = 0; i < columns.size(); ++i) {
      index[columns[i]] = i;
    }
    return index;
  }

  const std::string& field(
      const std::vector<std::string>& row,
      const std::unordered_map<std::string, std::size_t>& index,
      const std::string& name) {
    const auto found = index.find(name);
    if (found == index.end() || found->second >= row.size()) {
      throw std::runtime_error("missing capture column: " + name);
    }
    return row[found->second];
  }

  double number(const std::vector<std::string>& row,
                const std::unordered_map<std::string, std::size_t>& index,
                const std::string& name) {
    return std::stod(field(row, index, name));
  }

  std::int64_t integer64(
      const std::vector<std::string>& row,
      const std::unordered_map<std::string, std::size_t>& index,
      const std::string& name) {
    return std::stoll(field(row, index, name));
  }

  std::size_t integer(const std::vector<std::string>& row,
                      const std::unordered_map<std::string, std::size_t>& index,
                      const std::string& name) {
    return static_cast<std::size_t>(std::stoull(field(row, index, name)));
  }

  std::vector<FrameRecord> loadCapture(const std::filesystem::path& directory) {
    std::ifstream frames(directory / "frames.csv");
    if (!frames) {
      throw std::runtime_error("cannot open "
                               + (directory / "frames.csv").string());
    }
    std::string header_line;
    const auto index = readHeader(frames, header_line);
    std::vector<FrameRecord> records;
    std::string line;
    while (std::getline(frames, line)) {
      if (line.empty()) {
        continue;
      }
      const auto row = splitCsv(line);
      FrameRecord record;
      record.frame_index = integer(row, index, "index");
      record.sim_time_s = number(row, index, "sim_time_s");
      auto& input = record.input;
      input.state.header = {
          integer64(row, index, "stamp_ns"), integer(row, index, "sequence"),
          integer(row, index, "session"),
          static_cast<Frame>(
              static_cast<int>(number(row, index, "state_frame")))};
      input.state.scan_sequence = integer(row, index, "scan_sequence");
      input.state.scan_session = integer(row, index, "scan_session");
      input.state.pose.position = {number(row, index, "px"),
                                   number(row, index, "py"),
                                   number(row, index, "pz")};
      input.state.pose.orientation = pure::core::Quaterniond(
          number(row, index, "pqw"), number(row, index, "pqx"),
          number(row, index, "pqy"), number(row, index, "pqz"));
      input.state.pose.orientation.normalize();
      input.state.linear_velocity = {number(row, index, "vx"),
                                     number(row, index, "vy"),
                                     number(row, index, "vz")};
      input.state.angular_velocity = {number(row, index, "wx"),
                                      number(row, index, "wy"),
                                      number(row, index, "wz")};
      input.state.state = static_cast<LocalizationState>(
          static_cast<int>(number(row, index, "loc_state")));
      input.state.valid_until_ns = input.state.header.stamp_ns + 300000000LL;
      input.sensor_pose.position = {number(row, index, "sx"),
                                    number(row, index, "sy"),
                                    number(row, index, "sz")};
      input.sensor_pose.orientation = pure::core::Quaterniond(
          number(row, index, "sqw"), number(row, index, "sqx"),
          number(row, index, "sqy"), number(row, index, "sqz"));
      input.sensor_pose.orientation.normalize();
      input.robot.configured = true;
      input.robot.length_m = number(row, index, "robot_length");
      input.robot.width_m = number(row, index, "robot_width");
      input.robot.height_m = number(row, index, "robot_height");
      input.robot.safety_margin_m = number(row, index, "robot_margin");
      auto& scan = input.registered_scan;
      scan.header = {integer64(row, index, "scan_header_stamp_ns"),
                     integer(row, index, "scan_sequence"),
                     integer(row, index, "scan_session"),
                     static_cast<Frame>(
                         static_cast<int>(number(row, index, "scan_frame")))};
      scan.end_ns = integer64(row, index, "scan_end_ns");
      scan.complete = true;
      const auto scan_file = directory / field(row, index, "scan_file");
      const auto expected_points = integer(row, index, "point_count");
      std::ifstream binary(scan_file, std::ios::binary);
      if (!binary) {
        throw std::runtime_error("cannot open scan: " + scan_file.string());
      }
      std::uint32_t count = 0;
      binary.read(reinterpret_cast<char*>(&count), sizeof(count));
      if (!binary || count != expected_points || count > 5000000U) {
        throw std::runtime_error("invalid scan header: " + scan_file.string());
      }
      scan.points.resize(count);
      for (std::uint32_t i = 0; i < count; ++i) {
        float values[4];
        binary.read(reinterpret_cast<char*>(values), sizeof(values));
        if (!binary) {
          throw std::runtime_error("truncated scan: " + scan_file.string());
        }
        scan.points[i].position = {values[0], values[1], values[2]};
        scan.points[i].intensity = values[3];
      }
      records.push_back(std::move(record));
    }
    if (records.empty()) {
      throw std::runtime_error("capture contains no frames");
    }
    return records;
  }

  VariantSpec parseVariant(const std::string& name) {
    using pure::perception::ConfirmationMode;
    using pure::perception::MotionSegmentationMode;
    if (name == "L0") {
      return {name, ConfirmationMode::kLegacy, MotionSegmentationMode::kNone,
              false};
    }
    if (name == "C0") {
      return {name, ConfirmationMode::kCurrent, MotionSegmentationMode::kNone,
              false};
    }
    if (name == "C1") {
      return {name, ConfirmationMode::kCurrent,
              MotionSegmentationMode::kMDetector, false};
    }
    if (name == "R0") {
      return {name, ConfirmationMode::kWindow, MotionSegmentationMode::kNone,
              false};
    }
    if (name == "R1") {
      return {name, ConfirmationMode::kWindow,
              MotionSegmentationMode::kMDetector, false};
    }
    if (name == "R2") {
      return {name, ConfirmationMode::kWindow, MotionSegmentationMode::kNone,
              true};
    }
    if (name == "H0" || name == "hybrid") {
      return {name, ConfirmationMode::kWindow, MotionSegmentationMode::kHybrid,
              false};
    }
    throw std::invalid_argument("unknown dynamic replay variant: " + name);
  }

  double quantile(std::vector<double> values, double q) {
    if (values.empty()) {
      return 0.0;
    }
    std::sort(values.begin(), values.end());
    const auto position = static_cast<std::size_t>(
        std::ceil(static_cast<double>(values.size()) * q));
    return values[std::min(position, values.size()) - 1];
  }

  void writeVariant(const VariantSpec& spec,
                    const std::vector<FrameRecord>& records,
                    const pure::perception::DynamicTrackerOptions& base_options,
                    const std::filesystem::path& output,
                    const std::filesystem::path& m_detector_config,
                    std::ostringstream& summary) {
    pure::perception::DynamicPipelineOptions options;
    options.tracker = base_options;
    options.tracker.confirmation = spec.confirmation;
    options.tracker.static_support.enabled = spec.static_support;
    options.segmentation = spec.segmentation;
    options.m_detector_config = m_detector_config;
    pure::perception::DynamicPipeline pipeline(options);
    std::ofstream stream(output / (spec.name + ".jsonl"), std::ios::trunc);
    if (!stream) {
      throw std::runtime_error("cannot write variant output: " + spec.name);
    }
    std::vector<double> times;
    std::size_t total_obstacles = 0;
    for (const auto& record : records) {
      const auto start = std::chrono::steady_clock::now();
      const auto obstacles = pipeline.update(record.input);
      const auto end = std::chrono::steady_clock::now();
      const double elapsed =
          std::chrono::duration<double, std::milli>(end - start).count();
      times.push_back(elapsed);
      total_obstacles += obstacles.size();
      std::ostringstream line;
      line << std::fixed << std::setprecision(9);
      line << "{\"frame_index\":" << record.frame_index
           << ",\"sim_time_s\":" << record.sim_time_s
           << ",\"time_ms\":" << elapsed << ",\"obstacles\":[";
      for (std::size_t i = 0; i < obstacles.size(); ++i) {
        if (i != 0) {
          line << ',';
        }
        const auto& obstacle = obstacles[i];
        line << "{\"track_id\":" << obstacle.track_id
             << ",\"x\":" << obstacle.position.x()
             << ",\"y\":" << obstacle.position.y()
             << ",\"z\":" << obstacle.position.z()
             << ",\"vx\":" << obstacle.velocity.x()
             << ",\"vy\":" << obstacle.velocity.y()
             << ",\"vz\":" << obstacle.velocity.z()
             << ",\"radius_m\":" << obstacle.radius_m
             << ",\"valid_until_ns\":" << obstacle.valid_until_ns
             << ",\"confirmed\":" << (obstacle.confirmed ? "true" : "false")
             << '}';
      }
      line << "]}\n";
      stream << line.str();
    }
    const auto& stats = pipeline.stats();
    if (spec.name != "L0") {
      summary << ',';
    }
    summary << '"' << spec.name << "\":{"
            << "\"frames\":" << stats.frames
            << ",\"valid_frames\":" << stats.valid_frames
            << ",\"incomplete_frames\":" << stats.incomplete_frames
            << ",\"duplicate_frames\":" << stats.duplicate_frames
            << ",\"reset_frames\":" << stats.reset_frames
            << ",\"empty_scans\":" << stats.empty_scans
            << ",\"m_detector_input_points\":" << stats.m_detector_input_points
            << ",\"m_detector_output_points\":"
            << stats.m_detector_output_points
            << ",\"output_obstacles\":" << total_obstacles
            << ",\"candidates_created\":" << stats.candidates_created
            << ",\"candidates_confirmed\":" << stats.candidates_confirmed
            << ",\"candidates_suppressed\":" << stats.candidates_suppressed
            << ",\"tracks_removed\":" << stats.tracks_removed
            << ",\"time_p50_ms\":" << quantile(times, 0.50)
            << ",\"time_p95_ms\":" << quantile(times, 0.95)
            << ",\"time_p99_ms\":" << quantile(times, 0.99)
            << ",\"time_mean_ms\":"
            << (times.empty() ? 0.0
                              : std::accumulate(times.begin(), times.end(), 0.0)
                                    / static_cast<double>(times.size()))
            << '}';
  }
  ReplayOptions loadOptions(int argc, char** argv) {
    ReplayOptions o;
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--help") {
        std::cout << "Usage: pure_nav_dynamic_replay --capture DIR "
                     "--output DIR [--variants L0,C0,C1,R0,R1,R2,H0] "
                     "[--tracker-config FILE] [--m-detector-config FILE]\n";
        o.help = true;
        return o;
      }
      if (++i == argc) {
        throw std::invalid_argument("missing argument: " + arg);
      }
      if (arg == "--capture") {
        o.capture = argv[i];
      } else if (arg == "--output") {
        o.output = argv[i];
      } else if (arg == "--tracker-config") {
        o.tracker_config = argv[i];
      } else if (arg == "--m-detector-config") {
        o.m_detector_config = argv[i];
      } else if (arg == "--variants") {
        const std::string list = argv[i];
        o.variants.clear();
        std::istringstream stream(list);
        std::string name;
        while (std::getline(stream, name, ',')) {
          if (!name.empty()) {
            o.variants.push_back(name);
          }
        }
      } else {
        throw std::invalid_argument("unknown option: " + arg);
      }
    }
    if (o.capture.empty() || o.output.empty() || o.variants.empty()) {
      throw std::invalid_argument(
          "--capture and --output are required; variants must not be empty");
    }
    return o;
  }
}  // namespace
