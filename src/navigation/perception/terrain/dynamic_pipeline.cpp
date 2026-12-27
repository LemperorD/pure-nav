#include "perception/terrain/dynamic_pipeline.hpp"

#include <stdexcept>
#include <utility>

#include "config/yaml.hpp"
#include "perception/M-detector/m_detector.hpp"

namespace pure::perception {
  namespace {
    ConfirmationMode parseConfirmation(const std::string& value) {
      if (value == "legacy") {
        return ConfirmationMode::kLegacy;
      }
      if (value == "current") {
        return ConfirmationMode::kCurrent;
      }
      if (value == "window") {
        return ConfirmationMode::kWindow;
      }
      throw std::invalid_argument(
          "dynamic_tracker confirmation must be legacy, current or window");
    }
  }  // namespace

  DynamicPipeline::DynamicPipeline(const DynamicPipelineOptions& options)
      : options_(options),
        tracker_(std::make_unique<DynamicTracker>(options.tracker)) {
    if (options_.segmentation != MotionSegmentationMode::kNone
        && options_.segmentation != MotionSegmentationMode::kMDetector
        && options_.segmentation != MotionSegmentationMode::kHybrid) {
      throw std::invalid_argument("invalid motion segmentation mode");
    }
    if (options_.segmentation != MotionSegmentationMode::kNone) {
      segmentation_ = std::make_unique<MDetector>(options_.m_detector_config);
    }
  }

  void DynamicPipeline::resetInternal() {
    if (tracker_) {
      tracker_->reset();
    }
    if (segmentation_) {
      segmentation_->init();
    }
    has_previous_ = false;
    previous_sequence_ = 0;
    previous_session_ = 0;
    previous_state_session_ = 0;
    previous_frame_ = core::Frame::kMap;
    previous_stamp_ns_ = 0;
    last_moving_points_ = {};
  }

  void DynamicPipeline::reset() {
    const bool had_stream = has_previous_;
    resetInternal();
    last_output_.clear();
    if (had_stream) {
      ++stats_.reset_frames;
    }
    stats_.active_tracks = 0;
    stats_.active_candidates = 0;
  }

  std::vector<core::DynamicObstacle> DynamicPipeline::update(
      const core::TerrainInput& input) {
    ++stats_.frames;
    const auto& header = input.state.header;
    const auto& scan = input.registered_scan;
    // 不完整或帧不匹配的扫描不进入算法，也不推进流身份，保留上次输出。
    if (!scan.complete || scan.header.frame != header.frame) {
      ++stats_.incomplete_frames;
      return last_output_;
    }
    if (segmentation_) {
      // M-detector 的时间与身份合同：扫描必须与状态严格对应。
      if (scan.header.session != header.session
          || scan.header.sequence != input.state.scan_sequence
          || scan.header.session != input.state.scan_session
          || scan.end_ns != header.stamp_ns) {
        ++stats_.incomplete_frames;
        return last_output_;
      }
    }
    const bool same_stream = has_previous_
                          && scan.header.session == previous_session_
                          && scan.header.frame == previous_frame_
                          && header.session == previous_state_session_;
    if (same_stream) {
      if (scan.header.sequence == previous_sequence_) {
        ++stats_.duplicate_frames;
        return last_output_;
      }
      if (scan.header.sequence < previous_sequence_) {
        ++stats_.out_of_order_frames;
        return last_output_;
      }
      if (header.stamp_ns <= previous_stamp_ns_) {
        ++stats_.out_of_order_frames;
        return last_output_;
      }
    }
    const double dt = has_previous_
                        ? (header.stamp_ns - previous_stamp_ns_) * 1e-9
                        : 0.0;
    if (has_previous_
        && (!same_stream || dt <= 0.0
            || dt > options_.tracker.max_frame_gap_s)) {
      resetInternal();
      ++stats_.reset_frames;
    }
    ++stats_.valid_frames;
    if (scan.points.empty()) {
      ++stats_.empty_scans;
    }
    std::vector<core::DynamicObstacle> result;
    if (segmentation_) {
      last_moving_points_ = segmentation_->movingPoints(input);
      stats_.m_detector_input_points += scan.points.size();
      stats_.m_detector_output_points += last_moving_points_.points.size();
      if (options_.segmentation == MotionSegmentationMode::kHybrid) {
        // 初始化或失定位时没有可用的世界系观测，不能延用跨定位中断的航迹。
        if (!last_moving_points_.complete) {
          tracker_->reset();
        } else {
          result = tracker_->update(input, &last_moving_points_);
        }
      } else {
        const core::TerrainInput tracking_input{
            last_moving_points_, input.sensor_pose, input.state, input.robot};
        result = tracker_->update(tracking_input);
      }
    } else {
      result = tracker_->update(input);
    }
    const auto& tracker_stats = tracker_->stats();
    stats_.candidates_created = tracker_stats.candidates_created;
    stats_.candidates_confirmed = tracker_stats.candidates_confirmed;
    stats_.candidates_suppressed = tracker_stats.candidates_suppressed;
    stats_.tracks_removed = tracker_stats.tracks_removed;
    stats_.active_tracks = tracker_stats.active_tracks;
    stats_.active_candidates = tracker_stats.active_candidates;
    stats_.output_obstacles += result.size();
    has_previous_ = true;
    previous_sequence_ = scan.header.sequence;
    previous_session_ = scan.header.session;
    previous_state_session_ = header.session;
    previous_frame_ = scan.header.frame;
    previous_stamp_ns_ = header.stamp_ns;
    last_output_ = std::move(result);
    return last_output_;
  }

  DynamicTrackerOptions loadDynamicTrackerOptions(
      const std::filesystem::path& path) {
    namespace cfg = common::config;
    const auto root = cfg::load(path);
    cfg::keys(root,
              {"version",
               "confirmation",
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
              "dynamic tracker");
    cfg::version(root);
    DynamicTrackerOptions options;
    try {
      if (root["confirmation"]) {
        options.confirmation = parseConfirmation(
            root["confirmation"].as<std::string>());
      }
      options.cluster_resolution_m = root["cluster_resolution_m"].as<double>(
          options.cluster_resolution_m);
      options.min_speed_mps = root["min_speed_mps"].as<double>(
          options.min_speed_mps);
      options.max_speed_mps = root["max_speed_mps"].as<double>(
          options.max_speed_mps);
      options.association_gate_m = root["association_gate_m"].as<double>(
          options.association_gate_m);
      options.measurement_noise_m = root["measurement_noise_m"].as<double>(
          options.measurement_noise_m);
      options.process_noise_mps2 = root["process_noise_mps2"].as<double>(
          options.process_noise_mps2);
      options.prediction_valid_s = root["prediction_valid_s"].as<double>(
          options.prediction_valid_s);
      options.max_coast_s = root["max_coast_s"].as<double>(options.max_coast_s);
      options.max_lost_frames = root["max_lost_frames"].as<int>(
          options.max_lost_frames);
      options.max_static_frames = root["max_static_frames"].as<int>(
          options.max_static_frames);
      options.min_confirm_hits = root["min_confirm_hits"].as<int>(
          options.min_confirm_hits);
      options.max_object_radius_m = root["max_object_radius_m"].as<double>(
          options.max_object_radius_m);
      options.min_cluster_points = root["min_cluster_points"].as<int>(
          options.min_cluster_points);
      options.confirmation_window_s = root["confirmation_window_s"].as<double>(
          options.confirmation_window_s);
      options.confirmation_min_hits = root["confirmation_min_hits"].as<int>(
          options.confirmation_min_hits);
      options.confirmation_min_span_s =
          root["confirmation_min_span_s"].as<double>(
              options.confirmation_min_span_s);
      options.confirmation_min_displacement_m =
          root["confirmation_min_displacement_m"].as<double>(
              options.confirmation_min_displacement_m);
      options.direction_consistency_min =
          root["direction_consistency_min"].as<double>(
              options.direction_consistency_min);
      options.regression_rms_max_m = root["regression_rms_max_m"].as<double>(
          options.regression_rms_max_m);
      options.max_candidate_count = root["max_candidate_count"].as<int>(
          options.max_candidate_count);
      options.max_candidate_observations =
          root["max_candidate_observations"].as<int>(
              options.max_candidate_observations);
      options.max_frame_gap_s = root["max_frame_gap_s"].as<double>(
          options.max_frame_gap_s);
      if (const auto support = root["static_support"]) {
        cfg::keys(support,
                  {"enabled", "resolution_m", "min_observation_frames",
                   "min_duration_s", "support_ratio", "local_radius_m"},
                  "dynamic tracker.static_support");
        auto& s = options.static_support;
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
    } catch (const YAML::Exception& error) {
      throw std::invalid_argument(std::string("invalid dynamic tracker value: ")
                                  + error.what());
    }
    // 复用追踪器构造校验，确保离线与运行时采用同一套边界检查。
    DynamicTracker check(options);
    return options;
  }
}  // namespace pure::perception
