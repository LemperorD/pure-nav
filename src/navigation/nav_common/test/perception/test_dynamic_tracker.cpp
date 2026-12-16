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
    auto moving = frame(1, 2.1);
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
    const auto first = frame(1, 2.1, 3.9);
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
    const auto second = frame(2, 2.2, 3.8);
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
    require(prediction.covers(1.5) && !prediction.covers(2.),
            "prediction truncated by lease");
    Vec3d position;
    require(prediction.positionAt(0, 0., position)
                && std::abs(position.y() - 1.) < 1e-9,
            "current frame position");
    const double expected = 1. + .5 * (1. - std::exp(-2.));
    require(prediction.positionAt(0, 1., position)
                && std::abs(position.y() - expected) < 1e-6,
            "decayed predicted displacement");

    obstacle.confirmed = false;
    const auto static_prediction =
        pure::navigation::detail::buildDynamicPrediction({obstacle}, now,
                                                         options);
    require(static_prediction.valid
                && static_prediction.positionAt(0, 1., position)
                && std::abs(position.y() - 1.) < 1e-9,
            "unconfirmed target must remain static");
    obstacle.valid_until_ns = now;
    require(!pure::navigation::detail::buildDynamicPrediction({obstacle}, now,
                                                              options)
                 .valid,
            "expired prediction lease");
  }
}  // namespace

int main() {
  try {
    tracksVelocityOcclusionAndSession();
    associatesTwoTargetsConsistently();
    dropsStoppedTarget();
    buildsTimeIndexedPrediction();
    std::cout << "dynamic tracker velocity, identities, prediction and "
                 "session reset passed\n";
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
  return 0;
}
