#include "predictor/vehicle_ekf.hpp"

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>

#include "autoaim_common/solver.hpp"
#include "autoaim_common/tracker.hpp"
#include "predictor/armor_pose.hpp"
#include "test_check.hpp"

namespace {
  namespace prediction = pure::autoaim::predictor;
  using namespace pure::core;
  constexpr double kPi = 3.14159265358979323846;

  template <typename Function>
  bool rejects(Function function) {
    try {
      function();
    } catch (const std::exception&) {
      return true;
    }
    return false;
  }

  prediction::ArmorObservation observation(double time, int face,
                                           bool noise = false) {
    // 独立刚体真值：0.20/0.31 m 双半径，B 组高 0.07 m，平移并自转。
    const double angle = 0.2 + 1.2 * time + face * kPi / 2;
    const double radius = face % 2 ? 0.31 : 0.20;
    prediction::ArmorObservation result;
    result.position = {4 + 0.12 * time - radius * std::cos(angle),
                       0.2 - 0.04 * time - radius * std::sin(angle),
                       0.25 + (face % 2 ? 0.07 : 0)};
    result.yaw_rad = std::remainder(angle, 2 * kPi);
    result.class_id = 3;
    result.color_id = 1;
    result.confidence = face % 2 ? 0.8 : 0.9;
    if (noise) {
      result.position += Eigen::Vector3d(0.002 * std::sin(13 * time + face),
                                         0.002 * std::cos(17 * time + face),
                                         0.001 * std::sin(11 * time + face));
      result.yaw_rad += 0.005 * std::sin(7 * time + face);
    }
    return result;
  }

  void checkCovariance(const prediction::VehicleEkf& filter) {
    const auto& covariance = filter.covariance();
    CHECK(covariance.allFinite());
    CHECK((covariance - covariance.transpose()).norm() < 1e-10);
    const Eigen::SelfAdjointEigenSolver<prediction::VehicleCovariance> eigen(
        covariance);
    CHECK(eigen.info() == Eigen::Success);
    CHECK(eigen.eigenvalues().minCoeff() > -1e-10);
  }

  void testSingleFaceIsNotWholeGeometry() {
    prediction::VehicleEkf filter;
    const auto first = observation(0, 0);
    filter.initialize(first);
    for (int i = 0; i < 250; ++i) {
      filter.predict(0.01);
      CHECK(filter.update({first})[0] == 0);
    }
    CHECK(filter.observationCounts()[1] == 0);
    CHECK(filter.covariance()(8, 8)
          > 0.004);  // 静止单板不能消除半径/车心自由度。
    CHECK(filter.covariance()(9, 9) >= 0.08 * 0.08);
    CHECK(filter.covariance()(10, 10) >= 0.08 * 0.08);
    const auto ready = filter.geometryReady();
    CHECK(!ready[0] && !ready[1] && !ready[2]);
    checkCovariance(filter);
  }

  void testRotatingPartialObservations() {
    prediction::VehicleEkf filter;
    filter.initialize(observation(0, 0));
    int accepted = 0;
    for (int step = 1; step <= 1200; ++step) {
      const double time = step * 0.01;
      filter.predict(0.01);
      std::vector<int> visible;
      for (int face = 0; face < 4; ++face) {
        if (std::cos(0.2 + 1.2 * time + face * kPi / 2) > 0.12) {
          visible.push_back(face);
        }
      }
      CHECK(visible.size() <= 2);
      // 一部分帧只有一块板，其余帧两块板，并颠倒检测顺序/置信度。
      if (step % 3 == 0 && visible.size() > 1) {
        visible.resize(1);
      }
      if (step % 2) {
        std::reverse(visible.begin(), visible.end());
      }
      std::vector<prediction::ArmorObservation> input;
      for (int face : visible) {
        auto value = observation(time, face, true);
        value.confidence = step % 2 ? 0.75 : 0.95;
        input.push_back(value);
      }
      const auto matches = filter.update(input);
      for (std::size_t i = 0; i < matches.size(); ++i) {
        CHECK(matches[i] == visible[i]);
        accepted += matches[i] >= 0;
      }
      if (step % 100 == 0) {
        checkCovariance(filter);
      }
    }
    const auto& state = filter.state();
    CHECK(accepted > 1200);
    CHECK_NEAR(state[0], 5.44, 0.02);
    CHECK_NEAR(state[2], -0.28, 0.02);
    CHECK_NEAR(state[4], 0.25, 0.01);
    CHECK_NEAR(state[7], 1.2, 0.08);
    CHECK_NEAR(state[8], 0.20, 0.01);
    CHECK_NEAR(state[9], 0.31, 0.01);
    CHECK_NEAR(state[10], 0.07, 0.01);
    const auto ready = filter.geometryReady();
    CHECK(ready[0] && ready[1] && ready[2]);
    for (int face = 0; face < 4; ++face) {
      CHECK(
          (filter.armor(face).head<3>() - observation(12, face).position).norm()
          < 0.03);
      CHECK(filter.armorCovariance(face).diagonal().minCoeff() >= 0);
      const auto now = filter.armor(face).head<3>().eval();
      const auto velocity = filter.armorVelocity(face);
      auto advanced = filter;
      advanced.predict(1e-5);
      CHECK(((advanced.armor(face).head<3>() - now) / 1e-5 - velocity).norm()
            < 1e-4);
    }
  }

  void testOneToOneGatesAndPrediction() {
    prediction::VehicleEkf filter;
    filter.initialize(observation(0, 0));
    filter.predict(0.01);
    auto value = observation(0.01, 0);
    auto duplicate = value;
    duplicate.position.y() += 0.02;
    auto wrong_class = value;
    wrong_class.class_id = 4;
    auto wrong_color = value;
    wrong_color.color_id = 0;
    auto outlier = value;
    outlier.position.x() += 5;
    auto invalid = value;
    invalid.position.z() = std::numeric_limits<double>::quiet_NaN();
    const auto matches = filter.update(
        {value, duplicate, wrong_class, wrong_color, outlier, invalid});
    CHECK(std::count(matches.begin(), matches.end(), 0) == 1);
    CHECK(matches[2] == -1 && matches[3] == -1 && matches[4] == -1
          && matches[5] == -1);
    CHECK(filter.observedFaceMask() == 1);
    const auto counts = filter.observationCounts();
    CHECK(filter.update({value})[0]
          == -1);  // 同帧重复 update 也不能再次接受面 0。
    CHECK(filter.observationCounts() == counts);
    const double variance = filter.covariance()(0, 0);
    filter.predict(0.2);
    CHECK(filter.observedFaceMask() == 0);
    CHECK(filter.covariance()(0, 0) > variance);
    CHECK(filter.observationCounts() == counts);
    CHECK(rejects([&] { filter.predict(-1); }));
    CHECK(rejects([&] { filter.armor(4); }));
    CHECK(rejects(
        [&] { filter.update(std::vector<prediction::ArmorObservation>(17)); }));
    checkCovariance(filter);
  }

  Eigen::Matrix3d opticalInBase() {
    Eigen::Matrix3d result;
    result << 0, 0, 1, -1, 0, 0, 0, -1, 0;
    return result;
  }

  AutoAimInput inputAt(int sequence) {
    AutoAimInput input;
    input.image.header = {1000000000 + sequence * 10000000LL,
                          static_cast<std::uint64_t>(sequence), 10,
                          Frame::kCamera};
    input.image.width = 1280;
    input.image.height = 720;
    input.observer.header = input.image.header;
    input.observer.header.frame = Frame::kOdom;
    input.observer.header.session = 20;
    input.observer.status = DataStatus::kValid;
    input.observer.gimbal.header = input.observer.header;
    input.observer.gimbal.header.frame = Frame::kBase;
    input.observer.gimbal.status = DataStatus::kValid;
    input.camera.calibrated = true;
    input.camera.intrinsics << 900, 0, 640, 0, 890, 360, 0, 0, 1;
    input.camera.camera_in_gimbal.orientation = opticalInBase();
    return input;
  }

  DetectResult project(const AutoAimInput& input,
                       const prediction::ArmorObservation& armor,
                       double width = 0.135) {
    const auto& gimbal = input.observer.gimbal;
    const Quaterniond rotation = input.observer.base_pose.orientation
                               * Eigen::AngleAxisd(gimbal.yaw, Vec3d::UnitZ())
                               * Eigen::AngleAxisd(gimbal.pitch, Vec3d::UnitY())
                               * Eigen::AngleAxisd(gimbal.roll, Vec3d::UnitX());
    const auto world_in_base = rotation.toRotationMatrix();
    // 求值后保存矩阵，避免惰性乘积借用已销毁的临时旋转矩阵。
    const Eigen::Matrix3d world_in_camera =
        world_in_base
        * input.camera.camera_in_gimbal.orientation.toRotationMatrix();
    const Vec3d camera_origin = input.observer.base_pose.position
                              + world_in_base
                                    * input.camera.camera_in_gimbal.position;
    const Vec3d normal(std::cos(armor.yaw_rad), std::sin(armor.yaw_rad), 0);
    const Vec3d right = normal.cross(Vec3d::UnitZ());
    const Vec3d down = normal.cross(right);
    DetectResult result;
    result.class_id = armor.class_id;
    result.color_id = armor.color_id;
    result.confidence = armor.confidence;
    const std::array<Eigen::Vector2d, 4> object{
        {{-width / 2, -0.055 / 2},
         {-width / 2, 0.055 / 2},
         {width / 2, 0.055 / 2},
         {width / 2, -0.055 / 2}}
    };
    for (const auto& point : object) {
      const Vec3d world = armor.position + right * point.x() + down * point.y();
      const Vec3d camera = world_in_camera.transpose()
                         * (world - camera_origin);
      const Vec3d pixel = input.camera.intrinsics * (camera / camera.z());
      result.keypoints.push_back({pixel.x(), pixel.y()});
    }
    return result;
  }

  DetectionFrame detectionAt(const AutoAimInput& input) {
    DetectionFrame frame;
    frame.header = input.image.header;
    frame.status = DataStatus::kValid;
    frame.detections.push_back(project(input, observation(0, 0)));
    return frame;
  }

  void testPoseAndTransforms() {
    auto input = inputAt(1);
    input.observer.base_pose.position = {0.3, -0.1, 0.05};
    input.observer.base_pose.orientation =
        Eigen::AngleAxisd(0.1, Vec3d::UnitZ())
        * Eigen::AngleAxisd(0.08, Vec3d::UnitY());
    input.observer.gimbal.yaw = 0.15;
    input.observer.gimbal.pitch = -0.12;
    input.observer.gimbal.roll = 0.04;
    input.camera.camera_in_gimbal.position = {0.02, 0.01, -0.03};
    auto frame = detectionAt(input);
    auto product = pure::autoaim::makeTrackerFactoryFor("vehicle_ekf")
                       ->createTypedProduct();
    product->init();
    auto* tracker = dynamic_cast<ITracker*>(product.get());
    CHECK(tracker != nullptr);
    auto result = tracker->track(input, frame);
    CHECK(result.tracking == TrackingState::kAcquiring);
    CHECK(result.vehicle.has_value());
    if (!result.vehicle) {
      return;
    }
    CHECK((result.pose.position - observation(0, 0).position).norm() < 1e-5);
    CHECK_NEAR(result.vehicle->yaw_rad, 0.2, 1e-5);
    CHECK(result.vehicle->observed_face_mask == 1);
    CHECK(!result.vehicle->geometry.all_ready);
    CHECK_NEAR(result.vehicle->geometry.stddev_m[1], 0.08, 1e-10);
    CHECK_NEAR(result.vehicle->geometry.stddev_m[2], 0.08, 1e-10);
    for (int i = 0; i < 3; ++i) {
      CHECK_NEAR(result.vehicle->geometry.stddev_m[i]
                     * result.vehicle->geometry.stddev_m[i],
                 result.vehicle->geometry.covariance(i, i), 1e-12);
    }
    // 大板类别通过配置选择真实尺寸，不能按统一小板尺寸恢复深度。
    product->init();
    auto hero = observation(0, 0);
    hero.class_id = 1;
    frame.detections = {project(input, hero, 0.23)};
    result = tracker->track(input, frame);
    CHECK((result.pose.position - hero.position).norm() < 1e-5);

    const auto& points = frame.detections.front().keypoints;
    std::array<Eigen::Vector2d, 4> corners;
    for (int i = 0; i < 4; ++i) {
      corners[i] = {points[i].x, points[i].y};
    }
    auto bad = corners;
    std::swap(bad[1], bad[2]);
    CHECK(!prediction::estimateArmorPose(bad, input.camera.intrinsics, {},
                                         {0.23, 0.055}, 3));
    CHECK(!prediction::estimateArmorPose(corners, input.camera.intrinsics,
                                         {0, 0}, {0.23, 0.055}, 3));
    auto bad_k = input.camera.intrinsics;
    bad_k(0, 0) = 0;
    CHECK(!prediction::estimateArmorPose(corners, bad_k, {}, {0.23, 0.055}, 3));
  }

  void testLifecycleAndInputGuards() {
    auto product = pure::autoaim::makeTrackerFactoryFor("vehicle_ekf")
                       ->createTypedProduct();
    auto* tracker = dynamic_cast<ITracker*>(product.get());
    auto input = inputAt(1);
    CHECK(rejects([&] { tracker->track(input, detectionAt(input)); }));
    product->init();
    TargetState result;
    for (int i = 1; i <= 3; ++i) {
      input = inputAt(i);
      result = tracker->track(input, detectionAt(input));
    }
    CHECK(result.tracking == TrackingState::kTracking);
    const auto first_id = result.track_id;
    CHECK(tracker->track(input, detectionAt(input)).tracking
          == TrackingState::kLost);

    auto wrong_stamp = inputAt(4);
    auto mismatched = detectionAt(wrong_stamp);
    mismatched.header.sequence++;
    CHECK(tracker->track(wrong_stamp, mismatched).tracking
          == TrackingState::kLost);
    wrong_stamp.observer.gimbal.status = DataStatus::kInvalid;
    CHECK(tracker->track(wrong_stamp, detectionAt(wrong_stamp)).tracking
          == TrackingState::kLost);
    wrong_stamp = inputAt(4);
    wrong_stamp.observer.gimbal.header.stamp_ns--;
    CHECK(tracker->track(wrong_stamp, detectionAt(wrong_stamp)).tracking
          == TrackingState::kLost);

    // 失败检测即使残留非空结果也不得更新；预测期限锚定最后真实量测。
    input = inputAt(32);  // 距第 3 帧 0.29 s。
    auto failed = detectionAt(input);
    failed.status = DataStatus::kInvalid;
    result = tracker->track(input, failed);
    CHECK(result.tracking == TrackingState::kPredicting);
    CHECK(result.valid_until_ns
          == inputAt(3).image.header.stamp_ns + 300000000);
    CHECK(result.vehicle && result.vehicle->observed_face_mask == 0);
    auto solver_product =
        pure::autoaim::makeSolverFactoryFor("gimbal")->createTypedProduct();
    solver_product->init();
    auto* solver = dynamic_cast<IAimSolver*>(solver_product.get());
    auto prediction = tracker->predict(
        solver->predictionRequest(input.image.header.stamp_ns));
    const auto solution = solver->solve(prediction, input.observer,
                                        input.image.header.stamp_ns);
    CHECK(solution.status == DataStatus::kValid);
    CHECK(solution.valid_until_ns == result.valid_until_ns);
    prediction.tracking = TrackingState::kAcquiring;
    CHECK(solver->solve(prediction, input.observer, input.image.header.stamp_ns)
              .status
          == DataStatus::kInvalid);

    input = inputAt(34);
    auto empty = detectionAt(input);
    empty.detections.clear();
    result = tracker->track(input, empty);
    CHECK(result.tracking == TrackingState::kLost && !result.vehicle);
    input = inputAt(35);
    result = tracker->track(input, detectionAt(input));
    CHECK(result.track_id > first_id
          && result.tracking == TrackingState::kAcquiring);
    const auto reacquired_id = result.track_id;
    input = inputAt(1);  // 来源重启：更换 session，允许序号与时钟重新开始。
    input.image.header.session++;
    result = tracker->track(input, detectionAt(input));
    CHECK(result.track_id > reacquired_id
          && result.tracking == TrackingState::kAcquiring);
    CHECK(result.vehicle && result.vehicle->geometry.observation_count[0] == 1);

    product->init();
    auto missing = detectionAt(input);
    missing.detections[0].keypoints.resize(1);
    CHECK(tracker->track(input, missing).tracking == TrackingState::kLost);
  }

  void testPredictionSequence() {
    auto factory = pure::autoaim::makeTrackerFactoryFor("vehicle_ekf");
    auto product = factory->createTypedProduct(),
         twin_product = factory->createTypedProduct();
    auto* tracker = dynamic_cast<ITracker*>(product.get());
    auto* twin = dynamic_cast<ITracker*>(twin_product.get());
    product->init();
    twin_product->init();
    TargetState result;
    const auto movingFrame = [&](const AutoAimInput& input, double time) {
      auto frame = detectionAt(input);
      frame.detections.clear();
      for (int face = 0; face < 4; ++face) {
        const auto o = observation(time, face);
        if (std::cos(o.yaw_rad) > .15) {
          frame.detections.push_back(project(input, o));
        }
      }
      return frame;
    };
    for (int step = 1; step <= 600; ++step) {
      const auto input = inputAt(step);
      const auto frame = movingFrame(input, step * .01);
      result = tracker->track(input, frame);
      twin->track(input, frame);
    }
    CHECK(result.vehicle.has_value());
    CHECK(result.tracking == TrackingState::kTracking);
    const auto forecast = tracker->predict(
        {result.header.stamp_ns + 5000000, 10000000, 21});
    CHECK(forecast.points.size() == 21);
    CHECK(forecast.header.stamp_ns == result.header.stamp_ns);
    const auto& model = *result.vehicle;
    const int face = model.selected_face_index;
    const double radius = model.geometry.radii_m[face % 2];
    for (std::size_t k = 0; k < forecast.points.size(); ++k) {
      const double dt = .005 + k * .01;
      const double yaw = model.yaw_rad + model.yaw_rate_rps * dt
                       + face * kPi / 2;
      Vec3d expected = model.center_position + model.linear_velocity * dt
                     - radius * Vec3d(std::cos(yaw), std::sin(yaw), 0);
      if (face % 2) {
        expected.z() += model.geometry.height_difference_m;
      }
      const auto& point = forecast.points[k];
      CHECK((point.pose.position - expected).norm() < 1e-9);
      const Vec3d velocity = model.linear_velocity
                           + radius * model.yaw_rate_rps
                                 * Vec3d(std::sin(yaw), -std::cos(yaw), 0);
      CHECK((point.velocity - velocity).norm() < 1e-9);
    }
    const auto again = tracker->predict(
        {result.header.stamp_ns + 5000000, 10000000, 21});
    CHECK((again.points.back().pose.position
           - forecast.points.back().pose.position)
              .norm()
          < 1e-12);
    CHECK((forecast.points.back().pose.position - result.pose.position
           - result.velocity * .205)
              .norm()
          > .001);
    // 只对其中一个实例生成任意多次预测，随后真实更新仍与另一实例完全一致。
    const auto next = inputAt(601);
    const auto frame = movingFrame(next, 6.01);
    const auto a = tracker->track(next, frame), b = twin->track(next, frame);
    CHECK((a.pose.position - b.pose.position).norm() < 1e-12);
    CHECK((a.vehicle->covariance - b.vehicle->covariance).norm() < 1e-12);
  }

  void testConfigRejection() {
    const auto path = pure::autoaim::defaultTrackerConfigPath("vehicle_ekf");
    std::ifstream stream(path);
    const std::string original((std::istreambuf_iterator<char>(stream)), {});
    CHECK(!original.empty());
    const auto temporary =
        std::filesystem::temp_directory_path()
        / ("pure-nav-vehicle-"
           + std::to_string(
               std::chrono::steady_clock::now().time_since_epoch().count())
           + ".yaml");
    const std::vector<std::pair<std::string, std::string>> changes{
        {      "initial_radius_m: 0.25",        "initial_radius_m: 0.8"},
        {           "gate_yaw_rad: 0.9",            "gate_yaw_rad: 1.6"},
        {        "position_std_m: 0.03",         "position_std_m: .nan"},
        {"min_geometry_observations: 5", "min_geometry_observations: 0"},
        {        "large_class_ids: [1]",      "large_class_ids: [1, 1]"},
        {        "large_class_ids: [1]",         "large_class_ids: [6]"},
        {       "max_prediction_s: 0.3",         "max_prediction_s: 61"},
        {      "min_tracking_frames: 3",       "min_tracking_frames: 0"},
        {                     "filter:",        "filter:\n  unknown: 1"}
    };
    for (const auto& change : changes) {
      auto content = original;
      const auto at = content.find(change.first);
      CHECK(at != std::string::npos);
      if (at == std::string::npos) {
        continue;
      }
      content.replace(at, change.first.size(), change.second);
      std::ofstream(temporary) << content;
      CHECK(rejects([&] { pure::autoaim::makeTrackerFactory(temporary); }));
    }
    std::filesystem::remove(temporary);
  }
}  // namespace

int main() {
  pure_nav_test::run("model prediction sequence and non-mutating forecast",
                     testPredictionSequence);
  pure_nav_test::run("single plate does not identify hidden geometry",
                     testSingleFaceIsNotWholeGeometry);
  pure_nav_test::run("rotating vehicle with one/two visible plates",
                     testRotatingPartialObservations);
  pure_nav_test::run("one-to-one association and uncertainty prediction",
                     testOneToOneGatesAndPrediction);
  pure_nav_test::run("four-corner PnP and reference transforms",
                     testPoseAndTransforms);
  pure_nav_test::run("input identity, lifecycle and validity",
                     testLifecycleAndInputGuards);
  pure_nav_test::run("vehicle configuration rejection", testConfigRejection);
  return pure_nav_test::summary();
}
