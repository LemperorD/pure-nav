#include <cmath>
#include <iostream>
#include <stdexcept>

#include "nav_common/dynamic_forecast.hpp"
#include "perception/terrain/dynamic_tracker.hpp"

namespace {
  using namespace pure::core;

  void require(bool value, const char* message) {
    if (!value) {
      throw std::runtime_error(message);
    }
  }

  TerrainInput fixture() {
    TerrainInput input;
    input.robot.length_m = .2;
    input.robot.width_m = .2;
    return input;
  }

  void appendCluster(TerrainInput& input, double x, double y = 1.) {
    for (int i = 0; i < 5; ++i) {
      LidarPoint point;
      point.position = {float(x + i * .01), float(y), .4f};
      input.registered_scan.points.push_back(point);
    }
  }

  void appendWideCluster(TerrainInput& input, double x, double y = 1.) {
    // 约 1.6 m 长的连通点云，包围球半径约 0.8 m，超过默认墙体门限。
    for (int i = 0; i < 33; ++i) {
      LidarPoint point;
      point.position = {float(x + i * .05), float(y), .4f};
      input.registered_scan.points.push_back(point);
    }
  }

  void syncHeader(TerrainInput& input, Timestamp stamp_ns) {
    input.state.header = {stamp_ns, input.state.header.sequence + 1, 1,
                          Frame::kMap};
    input.registered_scan.header = input.state.header;
    input.registered_scan.complete = true;
    input.registered_scan.points.clear();
  }

  void tracksVelocityOcclusionAndSession() {
    pure::perception::DynamicTracker tracker;
    auto input = fixture();
    const auto frame = [&](int tick, double x) {
      syncHeader(input, 1000000000LL + tick * 200000000LL);
      appendCluster(input, x);
      return tracker.update(input);
    };
    require(frame(0, 2.).empty(), "first frame velocity invented");
    require(frame(1, 2.1).empty(), "candidate confirmed before minimum hits");
    require(frame(2, 2.2).empty(), "candidate confirmed before third frame");
    auto moving = frame(3, 2.3);
    require(moving.size() == 1 && std::abs(moving[0].velocity.x() - .5) < 1e-5
                && moving[0].confirmed && moving[0].track_id != 0,
            "metric constant velocity tracking and confirmation");
    const auto id = moving[0].track_id;
    input.state.header.stamp_ns += 200000000;
    input.registered_scan.points.clear();
    auto occluded = tracker.update(input);
    require(occluded.size() == 1 && occluded[0].track_id == id,
            "occlusion erased obstacle or identity");
    input.state.header.session = 2;
    require(tracker.update(input).empty(), "old session reused");
  }

  void associatesTwoTargetsConsistently() {
    pure::perception::DynamicTracker tracker;
    auto input = fixture();
    const auto frame = [&](int tick, double first, double second) {
      syncHeader(input, 1000000000LL + tick * 200000000LL);
      appendCluster(input, first);
      appendCluster(input, second);
      return tracker.update(input);
    };
    require(frame(0, 2., 4.).empty(), "two-target first frame");
    require(frame(1, 2.1, 3.9).empty(), "two targets confirmed too early");
    require(frame(2, 2.2, 3.8).empty(), "two targets confirmed before hits");
    const auto first = frame(3, 2.3, 3.7);
    require(first.size() == 2, "two targets tracked");
    std::uint64_t low_id = 0, high_id = 0;
    for (const auto& obstacle : first) {
      if (obstacle.velocity.x() > 0) {
        low_id = obstacle.track_id;
      } else {
        high_id = obstacle.track_id;
      }
    }
    require(low_id != 0 && high_id != 0 && low_id != high_id,
            "distinct track identities");
    const auto second = frame(4, 2.4, 3.6);
    require(second.size() == 2, "two targets remain tracked");
    for (const auto& obstacle : second) {
      if (obstacle.position.x() < 3.) {
        require(obstacle.track_id == low_id && obstacle.velocity.x() > 0,
                "near target identity swapped");
      } else {
        require(obstacle.track_id == high_id && obstacle.velocity.x() < 0,
                "far target identity swapped");
      }
    }
  }

  void dropsStoppedTarget() {
    pure::perception::DynamicTrackerOptions options;
    options.max_static_frames = 2;
    pure::perception::DynamicTracker tracker(options);
    auto input = fixture();
    double x = 2.;
    for (int tick = 0; tick < 4; ++tick, x += .1) {
      syncHeader(input, 1000000000LL + tick * 200000000LL);
      appendCluster(input, x);
      (void)tracker.update(input);
    }
    bool stopped = false;
    for (int tick = 4; tick < 16; ++tick) {
      syncHeader(input, 1000000000LL + tick * 200000000LL);
      appendCluster(input, x - .1);
      const auto output = tracker.update(input);
      if (output.empty()) {
        stopped = true;
      }
    }
    require(stopped, "stopped target persisted as moving");
  }

  void suppressesOversizedClusters() {
    // 墙体即使只露出局部，包围球半径也远超运动目标，不应建立航迹。
    pure::perception::DynamicTracker tracker;
    auto input = fixture();
    for (int tick = 0; tick < 4; ++tick) {
      syncHeader(input, 1000000000LL + tick * 200000000LL);
      appendWideCluster(input, 2. + tick * .01);
      require(tracker.update(input).empty(), "oversized wall cluster tracked");
    }
  }

  void suppressesVerticalDrift() {
    // 静态结构局部可见面变化会让质心在竖直方向漂移；地面目标只有水平
    // 位移才算运动，竖直漂移不得建立动态航迹。
    pure::perception::DynamicTracker tracker;
    auto input = fixture();
    for (int tick = 0; tick < 5; ++tick) {
      syncHeader(input, 1000000000LL + tick * 200000000LL);
      for (int i = 0; i < 5; ++i) {
        LidarPoint point;
        point.position = {float(2. + i * .01), 1.f, float(.4 + tick * .1)};
        input.registered_scan.points.push_back(point);
      }
      require(tracker.update(input).empty(),
              "vertical centroid drift tracked as moving target");
    }
  }

  void evaluatesWindowEvidence() {
    using namespace pure::perception;
    DynamicTrackerOptions options;
    options.confirmation = ConfirmationMode::kWindow;
    TrackCandidate candidate;
    for (int i = 0; i < 4; ++i) {
      MotionObservation observation;
      observation.stamp_ns = 1000000000LL + i * 200000000LL;
      observation.center_xy = Eigen::Vector2d(2.0 + 0.1 * i, 1.0);
      observation.point_count = 5;
      candidate.observations.push_back(observation);
    }
    const auto straight = evaluateMotionEvidence(candidate, options);
    require(straight.confirmed, "straight window motion not confirmed");
    require(std::abs(straight.velocity_mps.x() - 0.5) < 1e-6,
            "window LS velocity mismatch");
    require(std::abs(straight.displacement_m - 0.3) < 1e-6
                && straight.direction_consistency > 0.99
                && straight.regression_rms_m < 1e-6,
            "window displacement/consistency/RMS mismatch");

    // 往复抖动虽然存在单步位移，但方向和拟合残差不应通过窗口确认。
    TrackCandidate jitter;
    const Eigen::Vector2d zigzag[] = {
        { 2.0, 1.0},
        {2.08, 1.0},
        { 2.0, 1.0},
        {2.08, 1.0}
    };
    for (int i = 0; i < 4; ++i) {
      MotionObservation observation;
      observation.stamp_ns = 1000000000LL + i * 200000000LL;
      observation.center_xy = zigzag[i];
      jitter.observations.push_back(observation);
    }
    require(!evaluateMotionEvidence(jitter, options).confirmed,
            "jitter confirmed as window motion");

    TrackCandidate regressed = candidate;
    regressed.observations[2].stamp_ns = regressed.observations[1].stamp_ns;
    require(!evaluateMotionEvidence(regressed, options).confirmed,
            "non-monotonic window times accepted");

    // 0.2 m/s 慢速目标在更长的 5 帧窗口内达到净位移门限。
    TrackCandidate slow;
    for (int i = 0; i < 5; ++i) {
      MotionObservation observation;
      observation.stamp_ns = 1000000000LL + i * 200000000LL;
      observation.center_xy = Eigen::Vector2d(2.0 + 0.04 * i, 1.0);
      slow.observations.push_back(observation);
    }
    require(evaluateMotionEvidence(slow, options).confirmed,
            "slow 0.2 m/s target rejected by window evidence");
  }

  void legacyAndWindowConfirmationModes() {
    using namespace pure::perception;
    auto fixtureInput = fixture();
    auto append = [&](TerrainInput& input, double x) {
      for (int i = 0; i < 5; ++i) {
        LidarPoint point;
        point.position = {float(x + i * .01), 1.f, .4f};
        input.registered_scan.points.push_back(point);
      }
    };

    DynamicTrackerOptions legacy_options;
    legacy_options.confirmation = ConfirmationMode::kLegacy;
    DynamicTracker legacy(legacy_options);
    auto legacy_input = fixtureInput;
    for (int tick = 0; tick < 2; ++tick) {
      syncHeader(legacy_input, 1000000000LL + tick * 200000000LL);
      append(legacy_input, 2. + tick * .1);
      const auto output = legacy.update(legacy_input);
      if (tick == 0) {
        require(output.empty(), "legacy confirmed on one frame");
      } else {
        require(output.size() == 1 && output[0].track_id == 1,
                "legacy two-frame confirmation failed");
      }
    }

    DynamicTrackerOptions window_options;
    window_options.confirmation = ConfirmationMode::kWindow;
    window_options.confirmation_window_s = 1.0;
    DynamicTracker window(window_options);
    auto window_input = fixtureInput;
    // 两个点簇的抖动候选不输出，也不占用公开 track_id。
    for (int tick = 0; tick < 8; ++tick) {
      syncHeader(window_input, 1000000000LL + tick * 200000000LL);
      append(window_input, tick % 2 == 0 ? 2.0 : 2.07);
      const auto output = window.update(window_input);
      require(output.empty(), "window output unconfirmed candidate");
      require(window.trackCount() == 0, "candidate counted as confirmed track");
    }
    require(window.candidateCount() > 0, "jitter candidate disappeared");
    // 新的匀速目标通过窗口证据后应获得第一个公开 ID。
    bool confirmed = false;
    for (int tick = 8; tick < 13; ++tick) {
      syncHeader(window_input, 1000000000LL + tick * 200000000LL);
      append(window_input, 4.0 + (tick - 8) * .12);
      const auto output = window.update(window_input);
      if (!output.empty()) {
        require(output[0].track_id == 1, "candidate consumed public track id");
        require(output[0].confirmed, "window output not confirmed");
        confirmed = true;
        break;
      }
    }
    require(confirmed, "straight window target never confirmed");
  }

  void staticSupportSuppressesStableClutter() {
    using namespace pure::perception;
    DynamicTrackerOptions base;
    base.confirmation = ConfirmationMode::kWindow;
    base.confirmation_window_s = 1.0;
    base.static_support.enabled = true;
    base.static_support.resolution_m = 0.20;
    base.static_support.min_observation_frames = 3;
    base.static_support.min_duration_s = 0.2;
    base.static_support.support_ratio = 0.85;

    auto run = [&](bool enable_support) {
      auto options = base;
      options.static_support.enabled = enable_support;
      DynamicTracker tracker(options);
      auto input = fixture();
      auto appendShift = [&](double shift) {
        for (int i = 0; i < 5; ++i) {
          LidarPoint point;
          point.position = {float(3.0 + i * .01 + shift), 1.f, .4f};
          input.registered_scan.points.push_back(point);
        }
      };
      bool output_nonempty = false;
      // 先建立稳定静态体素背景。
      for (int tick = 0; tick < 5; ++tick) {
        syncHeader(input, 1000000000LL + tick * 200000000LL);
        appendShift(0.0);
        (void)tracker.update(input);
      }
      // 质心缓慢漂移但完全落在已稳定静态体素内。
      for (int tick = 5; tick < 9; ++tick) {
        syncHeader(input, 1000000000LL + tick * 200000000LL);
        appendShift((tick - 4) * .0375);
        if (!tracker.update(input).empty()) {
          output_nonempty = true;
        }
      }
      return std::make_pair(output_nonempty, tracker.stats());
    };
    const auto disabled = run(false);
    const auto enabled = run(true);
    require(disabled.first, "moving clutter not tracked without ablation");
    require(!enabled.first,
            "stable static voxel support failed to suppress clutter");
    require(enabled.second.candidates_suppressed > 0,
            "static support suppression counter not incremented");
  }

  void buildsTimeIndexedPrediction() {
    const Timestamp now = 1000000000LL;
    DynamicObstacle obstacle;
    obstacle.header = {now, 1, 1, Frame::kMap};
    obstacle.position = {2., 1., .2};
    obstacle.velocity = {0., 1., 0.};
    obstacle.radius_m = .2;
    obstacle.valid_until_ns = now + 1500000000LL;
    obstacle.track_id = 7;
    obstacle.confirmed = true;
    pure::navigation::detail::DynamicPredictionOptions options;
    options.step_s = .1;
    options.horizon_s = 2.;
    options.velocity_decay_s = .5;
    const auto prediction = pure::navigation::detail::buildDynamicPrediction(
        {obstacle}, now, options);
    require(prediction.valid && prediction.frames.size() > 2,
            "valid prediction timeline");
    require(prediction.covers(2.), "horizon fixed at option horizon");
    Vec3d position;
    require(prediction.positionAt(0, 0., position)
                && std::abs(position.y() - 1.) < 1e-9,
            "current frame position");
    const double expected = 1. + .5 * (1. - std::exp(-2.));
    require(prediction.positionAt(0, 1., position)
                && std::abs(position.y() - expected) < 1e-6,
            "decayed predicted displacement");
    // 超过 valid_until_ns 后冻结在最后外推位置（trusted_s = 1.5 s），
    // 半径按 max_speed_mps × 超出时长膨胀并设 +0.5 m 上限。
    const double frozen = 1. + .5 * (1. - std::exp(-3.));
    require(prediction.positionAt(0, 2., position)
                && std::abs(position.y() - frozen) < 1e-6,
            "frozen after own lease");
    double radius = 0.;
    require(prediction.radiusAt(0, 2., radius)
                && std::abs(radius - (.2 + .5)) < 1e-9,
            "radius inflated after own lease");

    obstacle.confirmed = false;
    const auto static_prediction =
        pure::navigation::detail::buildDynamicPrediction({obstacle}, now,
                                                         options);
    require(static_prediction.valid
                && static_prediction.positionAt(0, 1., position)
                && std::abs(position.y() - 1.) < 1e-9,
            "unconfirmed target must remain static");
    obstacle.confirmed = true;
    obstacle.valid_until_ns = now;
    const auto expired = pure::navigation::detail::buildDynamicPrediction(
        {obstacle}, now, options);
    require(expired.valid && expired.positionAt(0, 0., position)
                && std::abs(position.y() - 1.) < 1e-9,
            "expired lease frozen at current pose");
  }
}  // namespace

int main() {
  try {
    tracksVelocityOcclusionAndSession();
    associatesTwoTargetsConsistently();
    dropsStoppedTarget();
    suppressesOversizedClusters();
    suppressesVerticalDrift();
    evaluatesWindowEvidence();
    legacyAndWindowConfirmationModes();
    staticSupportSuppressesStableClutter();
    buildsTimeIndexedPrediction();
    std::cout << "dynamic tracker velocity, identities, suppression, "
                 "prediction and session reset passed\n";
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
  return 0;
}
