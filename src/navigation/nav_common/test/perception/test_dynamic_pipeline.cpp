#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

#include "perception/terrain/dynamic_pipeline.hpp"
#include "perception/terrain/dynamic_tracker.hpp"

namespace {
  using namespace pure::core;
  using pure::perception::DynamicPipeline;
  using pure::perception::DynamicPipelineOptions;
  using pure::perception::MotionSegmentationMode;

  void check(bool value, const char* message) {
    if (!value) {
      throw std::runtime_error(message);
    }
  }

  TerrainInput frameInput(std::uint64_t sequence, Timestamp stamp,
                          std::uint64_t session, double x, bool complete = true,
                          std::uint64_t state_sequence = 0) {
    TerrainInput input;
    input.robot.length_m = .2;
    input.robot.width_m = .2;
    input.state.header = {stamp, sequence, session, Frame::kMap};
    input.state.scan_sequence = state_sequence == 0 ? sequence : state_sequence;
    input.state.scan_session = session;
    input.state.state = LocalizationState::kTracking;
    auto& scan = input.registered_scan;
    scan.header = {stamp, input.state.scan_sequence, session, Frame::kMap};
    scan.end_ns = stamp;
    scan.complete = complete;
    if (complete) {
      for (int i = 0; i < 5; ++i) {
        LidarPoint point;
        point.position = {float(x + i * .01), 1.f, .4f};
        scan.points.push_back(point);
      }
    }
    return input;
  }

  void pipelineTrackingAndScanContracts() {
    DynamicPipelineOptions options;
    options.segmentation = MotionSegmentationMode::kNone;
    DynamicPipeline pipeline(options);
    auto output = pipeline.update(frameInput(1, 1000000000LL, 1, 2.0));
    check(output.empty(), "first pipeline frame produced obstacle");
    output = pipeline.update(frameInput(2, 1200000000LL, 1, 2.1));
    check(output.empty(), "second frame confirmed in current mode");
    output = pipeline.update(frameInput(3, 1400000000LL, 1, 2.2));
    check(output.empty(), "third frame confirmed in current mode");
    output = pipeline.update(frameInput(4, 1600000000LL, 1, 2.3));
    check(output.size() == 1 && output[0].track_id != 0,
          "current pipeline did not confirm moving target");

    // 不完整扫描保留上次输出但不推进流。
    const auto incomplete = frameInput(5, 1800000000LL, 1, 2.4, false);
    output = pipeline.update(incomplete);
    check(output.size() == 1, "incomplete scan dropped last output");
    check(pipeline.stats().incomplete_frames == 1,
          "incomplete scan counter missing");
    // 重复序号即使带有新时间戳也必须拒绝。
    auto duplicate = frameInput(4, 1800000000LL, 1, 2.4);
    output = pipeline.update(duplicate);
    check(output.size() == 1 && pipeline.stats().duplicate_frames == 1,
          "duplicate scan was not rejected");
    // 新会话清空航迹与候选历史。
    output = pipeline.update(frameInput(1, 2000000000LL, 2, 2.5));
    check(output.empty(), "session change leaked old tracks");
    check(pipeline.stats().reset_frames >= 1, "session reset counter missing");
    check(pipeline.stats().valid_frames == 5, "unexpected valid frame count");
  }

  void pipelineResetAndEmptyScan() {
    DynamicPipeline pipeline;
    auto first = pipeline.update(frameInput(1, 1000000000LL, 1, 2.0));
    check(first.empty(), "initial frame not empty");
    auto empty = frameInput(2, 1200000000LL, 1, 2.0);
    empty.registered_scan.points.clear();
    (void)pipeline.update(empty);
    check(pipeline.stats().empty_scans == 1,
          "empty complete scan counter missing");
    pipeline.reset();
    check(pipeline.stats().active_tracks == 0
              && pipeline.stats().active_candidates == 0,
          "reset did not clear active trackers");
  }

  void pipelineMDetectorIntegration() {
    DynamicPipelineOptions options;
    options.segmentation = MotionSegmentationMode::kMDetector;
    DynamicPipeline pipeline(options);
    bool any_points = false;
    for (std::uint64_t i = 1; i < 18; ++i) {
      TerrainInput input;
      input.state.header = {static_cast<Timestamp>(i) * 100000000, i, 1,
                            Frame::kMap};
      input.state.scan_sequence = i;
      input.state.scan_session = 1;
      input.state.state = LocalizationState::kTracking;
      input.registered_scan.header = input.state.header;
      input.registered_scan.end_ns = input.state.header.stamp_ns;
      input.registered_scan.complete = true;
      input.robot.length_m = .2;
      input.robot.width_m = .2;
      const float depth = i == 17 ? 2.F : 5.F;
      for (int y = -6; y <= 6; ++y) {
        for (int z = -4; z <= 4; ++z) {
          LidarPoint point;
          point.position = {depth, depth * y * .02F, depth * z * .02F};
          point.intensity = 12;
          input.registered_scan.points.push_back(point);
        }
      }
      const auto obstacles = pipeline.update(input);
      check(pipeline.stats().m_detector_input_points > 0,
            "MDetector input point statistics missing");
      if (pipeline.stats().m_detector_output_points > 0) {
        any_points = true;
      }
      if (!obstacles.empty()) {
        check(obstacles[0].confirmed, "unconfirmed pipeline output");
      }
    }
    check(any_points, "MDetector segmentation produced no foreground");
  }

  TerrainInput arenaFrame(int sequence, bool wall, float y = 0) {
    auto input = frameInput(sequence, sequence * 100000000LL, 1, 3.);
    auto& points = input.registered_scan.points;
    points.clear();
    // 先扫描背景，再让一台宽 0.45 m 的步兵以 3 m/s 横穿并离开背景范围。
    const int half = wall ? 6 : 2;
    for (int j = -half; j <= half; ++j) {
      for (int k = 2; k <= 5; ++k) {
        LidarPoint p;
        p.position = wall ? Vec3f(6.F, j * .225F, k * .18F)
                          : Vec3f(3.F, y + j * .1125F, k * .09F);
        points.push_back(p);
      }
    }
    return input;
  }

  void arenaCrossing(MotionSegmentationMode mode) {
    DynamicPipelineOptions options;
    options.tracker = pure::perception::loadDynamicTrackerOptions(
        PURE_NAV_DYNAMIC_TRACKER_CONFIG);
    options.segmentation = mode;
    DynamicPipeline pipeline(options);
    for (int i = 1; i <= 8; ++i) {
      check(pipeline.update(arenaFrame(i, true)).empty(),
            "stationary background generated a track");
      check(pipeline.lastMovingPoints().points.empty(),
            "stationary wall produced foreground");
    }
    const bool hybrid = mode == MotionSegmentationMode::kHybrid;
    std::uint64_t id = 0;
    for (int j = 0; j < (hybrid ? 6 : 3); ++j) {
      const auto input = arenaFrame(9 + j, false, (j - 1) * .3F);
      const auto tracks = pipeline.update(input);
      const auto& moving = pipeline.lastMovingPoints();
      if (mode != MotionSegmentationMode::kNone) {
        check(moving.complete
                  && moving.header.sequence == input.state.scan_sequence,
              "foreground identity mismatch");
        if (j < 3) {
          check(moving.points.size() >= 6, "crossing foreground missing");
        }
      } else {
        check(!moving.complete && moving.points.empty(),
              "tracker-only mode exposed segmentation");
      }
      if (j == 5) {
        check(moving.points.empty(), "miss fixture still has foreground");
      }
      if (j < (hybrid ? 1 : 2)) {
        check(tracks.empty(), "premature confirmation");
      } else {
        check(
            tracks.size() == 1 && tracks.front().confirmed
                && tracks.front().header.sequence == input.state.header.sequence
                && tracks.front().velocity.y() > 2.,
            "crossing target lost, coasting or confirmed late");
        check(id == 0 || tracks.front().track_id == id,
              "track identity changed");
        id = tracks.front().track_id;
      }
    }
    pipeline.reset();
    check(!pipeline.lastMovingPoints().complete
              && pipeline.lastMovingPoints().points.empty(),
          "reset left stale foreground");
    for (int i = 1; i <= 18; ++i) {
      check(pipeline.update(arenaFrame(i, false)).empty(),
            "stationary infantry generated track");
      check(pipeline.lastMovingPoints().points.empty(),
            "static infantry segmented");
    }
  }

  void hybridWithoutBackground() {
    DynamicPipelineOptions options;
    options.segmentation = MotionSegmentationMode::kHybrid;
    options.tracker.confirmation = pure::perception::ConfirmationMode::kWindow;
    DynamicPipeline pipeline(options);
    for (int i = 1; i <= 3; ++i) {
      const auto tracks = pipeline.update(arenaFrame(i, false, .3F * i));
      check(pipeline.lastMovingPoints().points.empty(),
            "unexpected motion support");
      check(tracks.size() == (i == 3 ? 1U : 0U),
            "unsupported cluster did not use full confirmation window");
    }
    auto lost = arenaFrame(4, false);
    lost.state.state = LocalizationState::kLost;
    check(
        pipeline.update(lost).empty() && !pipeline.lastMovingPoints().complete,
        "hybrid tracker retained tracks across localization loss");
  }

  void pipelineConfigLoading() {
    const auto loaded = pure::perception::loadDynamicTrackerOptions(
        PURE_NAV_DYNAMIC_TRACKER_CONFIG);
    pure::perception::DynamicTracker check_tracker(loaded);
    check(loaded.confirmation == pure::perception::ConfirmationMode::kWindow,
          "default config confirmation mismatch");
    check(loaded.confirmation_min_hits == 3 && !loaded.static_support.enabled,
          "default config values mismatch");
    const auto path = std::filesystem::temp_directory_path()
                    / "pure-nav-invalid-dynamic.yaml";
    std::ofstream(path) << "version: 1\nconfirmation: bogus\n";
    bool rejected = false;
    try {
      (void)pure::perception::loadDynamicTrackerOptions(path);
    } catch (const std::invalid_argument&) {
      rejected = true;
    }
    std::filesystem::remove(path);
    check(rejected, "invalid confirmation mode accepted");
  }
}  // namespace

int main() {
  try {
    pipelineTrackingAndScanContracts();
    pipelineResetAndEmptyScan();
    pipelineMDetectorIntegration();
    for (auto mode :
         {MotionSegmentationMode::kNone, MotionSegmentationMode::kMDetector,
          MotionSegmentationMode::kHybrid}) {
      arenaCrossing(mode);
    }
    hybridWithoutBackground();
    pipelineConfigLoading();
    std::cout << "dynamic pipeline contracts, reset, MDetector and config "
                 "passed\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
