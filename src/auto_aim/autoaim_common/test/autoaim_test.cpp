#include <cmath>
#include <cstdint>
#include <limits>

#include "autoaim_common/detector.hpp"
#include "autoaim_common/solver.hpp"
#include "autoaim_common/tracker.hpp"
#include "test_check.hpp"

namespace {
  using namespace pure::core;
  using namespace pure::autoaim;
  constexpr double kPi = 3.14159265358979323846;

  void testFactories() {
    auto detector = makeDetectorFactoryFor("color_detector");
    auto tracker = makeTrackerFactoryFor("constant_velocity");
    auto solver = makeSolverFactoryFor("gimbal");
    auto detector_product = detector->createTypedProduct();
    auto tracker_product = tracker->createTypedProduct();
    auto solver_product = solver->createTypedProduct();
    CHECK(dynamic_cast<IDetector*>(detector_product.get()) != nullptr);
    CHECK(dynamic_cast<ITracker*>(tracker_product.get()) != nullptr);
    CHECK(dynamic_cast<IAimSolver*>(solver_product.get()) != nullptr);
    CHECK(detector_product->module() == AutoAimModule::kDetector);
    CHECK(tracker_product->module() == AutoAimModule::kTracker);
    CHECK(solver_product->module() == AutoAimModule::kSolver);
    detector_product->init();
    tracker_product->init();
    solver_product->init();
    CHECK(detector_product->getFreq() > 0);

    bool rejected = false;
    try {
      (void)defaultDetectorConfigPath("unknown");
    } catch (const std::invalid_argument&) {
      rejected = true;
    }
    CHECK(rejected);
  }

  void testDetector() {
    auto factory = makeDetectorFactoryFor("color_detector");
    auto product = factory->createTypedProduct();
    auto* detector = dynamic_cast<IDetector*>(product.get());
    detector->init();

    Image unknown;
    unknown.header.frame = Frame::kCamera;
    unknown.format = PixelFormat::kUnknown;
    CHECK(detector->detect(unknown).status == DataStatus::kInvalid);

    // 10x10 RGB，中央 4x4 为纯蓝色目标。
    Image image;
    image.header.frame = Frame::kCamera;
    image.header.session = 1;
    image.header.sequence = 1;
    image.header.stamp_ns = 100;
    image.width = 10;
    image.height = 10;
    image.format = PixelFormat::kRgb8;
    image.stride_bytes = 30;
    image.pixels.assign(300, 0);
    for (std::size_t y = 3; y <= 6; ++y) {
      for (std::size_t x = 3; x <= 6; ++x) {
        std::uint8_t* pixel = &image.pixels[(y * 10 + x) * 3];
        pixel[0] = 0;
        pixel[1] = 0;
        pixel[2] = 255;
      }
    }
    const auto frame = detector->detect(image);
    CHECK(frame.status == DataStatus::kValid);
    CHECK(frame.header.sequence == image.header.sequence);
    CHECK(frame.detections.size() == 1);
    if (!frame.detections.empty()) {
      CHECK(frame.detections[0].class_id == 0);
      CHECK_NEAR(frame.detections[0].bounding_box.width, 4.0, 1e-9);
      CHECK_NEAR(frame.detections[0].bounding_box.height, 4.0, 1e-9);
      CHECK_NEAR(frame.detections[0].bounding_box.x, 3.0, 1e-9);
      CHECK_NEAR(frame.detections[0].bounding_box.y, 3.0, 1e-9);
    }
  }

  void testTracker() {
    auto factory = makeTrackerFactoryFor("constant_velocity");
    auto product = factory->createTypedProduct();
    auto* tracker = dynamic_cast<ITracker*>(product.get());
    tracker->init();

    AutoAimInput input;
    input.camera.calibrated = true;
    input.camera.intrinsics << 100, 0, 320, 0, 100, 240, 0, 0, 1;
    input.camera.camera_in_gimbal.orientation = Quaterniond::Identity();
    input.observer.status = DataStatus::kValid;
    input.observer.header.frame = Frame::kMap;
    input.observer.base_pose.orientation = Quaterniond::Identity();
    input.observer.gimbal.status = DataStatus::kValid;

    // 目标在相机正前方 2 m：框宽 fx*W/Z、框高 fy*H/Z，居中。
    DetectionFrame detections;
    detections.header.frame = Frame::kCamera;
    detections.status = DataStatus::kValid;
    DetectResult detection;
    detection.bounding_box = {320 - 6.75 / 2, 240 - 2.75 / 2, 6.75, 2.75};
    detection.confidence = 0.9;
    detection.class_id = 0;
    detections.detections.push_back(detection);

    const Timestamp step = 100000000;  // 0.1 s
    input.observer.header.stamp_ns = step;
    auto state = tracker->track(input, detections);
    CHECK(state.tracking == TrackingState::kTracking);
    CHECK_NEAR(state.pose.position.z(), 2.0, 0.1);

    for (int i = 1; i <= 10; ++i) {
      input.observer.header.stamp_ns = static_cast<Timestamp>(i + 1) * step;
      state = tracker->track(input, detections);
    }
    CHECK(state.tracking == TrackingState::kTracking);
    CHECK_NEAR(state.pose.position.z(), 2.0, 0.05);

    const auto forecast = tracker->predict(
        {state.header.stamp_ns + 10000000, 10000000, 21});
    CHECK(forecast.points.size() == 21);
    CHECK(forecast.header.stamp_ns == state.header.stamp_ns);
    CHECK(forecast.track_id == state.track_id);
    CHECK(forecast.valid_until_ns == state.valid_until_ns);
    for (std::size_t i = 0; i < forecast.points.size(); ++i) {
      const auto& point = forecast.points[i];
      CHECK(point.stamp_ns
            == state.header.stamp_ns
                   + static_cast<Timestamp>(i + 1) * 10000000);
      CHECK((point.pose.position - state.pose.position
             - state.velocity * ((i + 1) * .01))
                .norm()
            < 1e-10);
    }
    const auto partial = tracker->predict(
        {state.valid_until_ns - 10000000, 10000000, 21});
    CHECK(partial.points.size() == 2);
    CHECK(tracker->predict({state.valid_until_ns, 10000000, 1}).points.empty());
    for (const auto request : {
             TargetPredictionRequest{                                    0,          0,1                                                                                       },
             TargetPredictionRequest{                                    0,          1,   0},
             TargetPredictionRequest{                                    0,   10000000, 202},
             TargetPredictionRequest{                                    0, 1000000000,   4},
             TargetPredictionRequest{std::numeric_limits<Timestamp>::max(),          1,
                                     2                                                     }
    }) {
      bool rejected = false;
      try {
        (void)tracker->predict(request);
      } catch (const std::invalid_argument&) {
        rejected = true;
      }
      CHECK(rejected);
    }

    DetectionFrame no_detections;
    no_detections.header.frame = Frame::kCamera;
    no_detections.status = DataStatus::kValid;
    input.observer.header.stamp_ns = 12 * step;
    state = tracker->track(input, no_detections);
    CHECK(state.tracking == TrackingState::kPredicting);
    CHECK_NEAR(state.pose.position.z(), 2.0, 0.05);

    input.observer.header.stamp_ns = 16 * step;
    state = tracker->track(input, no_detections);
    CHECK(state.tracking == TrackingState::kLost);
    CHECK(
        tracker->predict({state.header.stamp_ns, 10000000, 21}).points.empty());
  }

  void testLidarAssist() {
    auto factory = makeTrackerFactoryFor("constant_velocity");
    auto product = factory->createTypedProduct();
    auto* tracker = dynamic_cast<ITracker*>(product.get());
    tracker->init();

    AutoAimInput input;
    input.camera.calibrated = true;
    input.camera.intrinsics << 100, 0, 320, 0, 100, 240, 0, 0, 1;
    input.camera.camera_in_gimbal.orientation = Quaterniond::Identity();
    input.observer.status = DataStatus::kValid;
    input.observer.header.frame = Frame::kMap;
    input.observer.base_pose.orientation = Quaterniond::Identity();
    input.observer.gimbal.status = DataStatus::kValid;
    input.observer.gimbal.header.frame = Frame::kBase;

    DetectionFrame detections;
    detections.header.frame = Frame::kCamera;
    detections.status = DataStatus::kValid;
    DetectResult detection;
    detection.bounding_box = {320 - 6.75 / 2, 240 - 2.75 / 2, 6.75, 2.75};
    detection.confidence = 0.9;
    detection.class_id = 0;
    detections.detections.push_back(detection);
    DetectionFrame none;
    none.header.frame = Frame::kCamera;
    none.status = DataStatus::kValid;

    constexpr Timestamp step = 100000000;
    TargetState state;
    for (int i = 0; i < 5; ++i) {
      input.observer.header.stamp_ns = (i + 1) * step;
      state = tracker->track(input, detections);
    }
    CHECK(state.tracking == TrackingState::kTracking);
    const Timestamp last_obs = 5 * step;

    const auto lidar_obstacle = [&](Timestamp now, Frame frame) {
      DynamicObstacle obstacle;
      obstacle.header = {now, 1, 1, frame};
      obstacle.position = {0, 0, 2};
      obstacle.velocity = {0, 1, 0};
      obstacle.radius_m = .2;
      obstacle.valid_until_ns = now + 1000000000;
      obstacle.track_id = 7;
      obstacle.confirmed = true;
      return obstacle;
    };

    input.observer.header.stamp_ns = last_obs + 400000000;
    input.lidar_obstacles = {
        lidar_obstacle(input.observer.header.stamp_ns, Frame::kMap)};
    state = tracker->track(input, none);
    CHECK(state.tracking == TrackingState::kPredicting && state.lidar_assisted
          && state.valid_until_ns > last_obs);
    CHECK(state.velocity.y() > .1);
    const auto forecast = tracker->predict(
        {input.observer.header.stamp_ns, 10000000, 3});
    CHECK(forecast.lidar_assisted && forecast.points.size() == 3);

    input.observer.header.stamp_ns = last_obs + 500000000;
    input.lidar_obstacles = {
        lidar_obstacle(input.observer.header.stamp_ns, Frame::kOdom)};
    state = tracker->track(input, none);
    CHECK(state.tracking == TrackingState::kLost && !state.lidar_assisted);

    input.observer.header.stamp_ns = last_obs + 600000000;
    input.lidar_obstacles = {
        lidar_obstacle(input.observer.header.stamp_ns, Frame::kMap)};
    state = tracker->track(input, none);
    CHECK(state.tracking == TrackingState::kPredicting && state.lidar_assisted);

    input.observer.header.stamp_ns = last_obs + 1300000000;
    input.lidar_obstacles = {
        lidar_obstacle(input.observer.header.stamp_ns, Frame::kMap)};
    state = tracker->track(input, none);
    CHECK(state.tracking == TrackingState::kLost);

    input.observer.header.stamp_ns = last_obs + 1400000000;
    input.lidar_obstacles.clear();
    state = tracker->track(input, detections);
    CHECK(state.tracking == TrackingState::kTracking && !state.lidar_assisted);
  }

  void testSolver() {
    auto factory = makeSolverFactoryFor("gimbal");
    auto product = factory->createTypedProduct();
    auto* solver = dynamic_cast<IAimSolver*>(product.get());
    solver->init();

    ObserverState observer;
    observer.status = DataStatus::kValid;
    observer.header.frame = Frame::kMap;
    observer.base_pose.orientation = Quaterniond::Identity();

    TargetPrediction target;
    target.points.resize(1);
    target.points.front().stamp_ns = 1000000000;
    target.header.frame = Frame::kMap;
    target.track_id = 1;
    target.tracking = TrackingState::kTracking;
    target.valid_until_ns = 2000000000;

    target.points.front().pose.position = Vec3d(1, 0, 0);
    auto solution = solver->solve(target, observer, 1000000000);
    CHECK(solution.status == DataStatus::kValid);
    CHECK_NEAR(solution.yaw_rad, 0.0, 1e-9);
    CHECK_NEAR(solution.pitch_rad, 0.0, 1e-9);

    target.points.front().pose.position = Vec3d(0, 1, 0);
    solution = solver->solve(target, observer, 1000000000);
    CHECK_NEAR(solution.yaw_rad, kPi / 2, 1e-9);

    target.points.front().pose.position = Vec3d(1, 0, 1);
    solution = solver->solve(target, observer, 1000000000);
    CHECK_NEAR(solution.pitch_rad, kPi / 4, 1e-9);

    target.tracking = TrackingState::kLost;
    solution = solver->solve(target, observer, 1000000000);
    CHECK(solution.status == DataStatus::kInvalid);
  }

}  // namespace

int main() {
  pure_nav_test::run("auto aim factories", testFactories);
  pure_nav_test::run("color detector", testDetector);
  pure_nav_test::run("constant velocity tracker", testTracker);
  pure_nav_test::run("lidar assisted visual hold", testLidarAssist);
  pure_nav_test::run("gimbal solver", testSolver);
  return pure_nav_test::summary();
}
