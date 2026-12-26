#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <fstream>
#include <limits>
#include <thread>

#include "autoaim_common/detector/neural_product.hpp"
#include "autoaim_common/runtime/parallel_predictors.hpp"
#include "autoaim_common/solver.hpp"
#include "autoaim_common/tracker.hpp"
#include "autoaim_common/tracker/special_product.hpp"
#include "predictor/outpost.hpp"
#include "predictor/rune_motion.hpp"
#include "test_check.hpp"

namespace {
  using namespace pure::core;
  namespace pred = pure::autoaim::predictor;
  namespace net = pure::autoaim::detector;
  constexpr double kPi = 3.14159265358979323846;
  template <typename F>
  bool rejects(F f) {
    try {
      f();
    } catch (const std::exception&) {
      return true;
    }
    return false;
  }
  pred::ArmorObservation outpostObservation(double time, int face,
                                            double speed) {
    const double theta = .2 + speed * time + face * 2 * kPi / 3;
    pred::ArmorObservation o;
    o.position = {4 - .2765 * std::cos(theta), .3 - .2765 * std::sin(theta),
                  .2};
    o.yaw_rad = std::remainder(theta, 2 * kPi);
    o.class_id = 6;
    o.color_id = 0;
    return o;
  }
  void testStaggeredOutpost() {
    for (double speed : {-2.5, 2.5}) {
      for (int shift = 0; shift < 3; ++shift) {
        const double levels[] = {.08, .31, .19};
        auto sample = [&](double time, int face) {
          auto o = outpostObservation(time, face, speed);
          o.position.z() = levels[(face + shift) % 3]
                         + .005 * std::sin(37 * time + face);
          return o;
        };
        pred::OutpostFilter filter;
        filter.initialize(sample(0, 0));
        CHECK(filter.covariance()(5, 5) > .01);
        for (int i = 1; i <= 360; ++i) {
          filter.predict(1. / 60);
          double time = i / 60.;
          std::vector<pred::ArmorObservation> seen;
          for (int f = 0; f < 3; ++f) {
            auto o = sample(time, f);
            if (std::cos(o.yaw_rad) > .15 && i % 13 != 0) {
              seen.push_back(o);
            }
          }
          filter.update(seen);
        }
        for (int f = 0; f < 3; ++f) {
          CHECK_NEAR(filter.armor(f, .1).z(), levels[(f + shift) % 3], .005);
        }
        CHECK_NEAR(filter.state()[4], speed, .05);
        CHECK(filter.covariance()(5, 5) < .001);
        filter.clear();
        filter.initialize(sample(0, 0));
        CHECK(filter.state().tail<2>().isZero());
      }
    }
    pred::OutpostOptions flat;
    flat.height_offset_std_m = 0;
    pred::OutpostFilter legacy(flat);
    legacy.initialize(outpostObservation(0, 0, 0));
    auto other = outpostObservation(0, 1, 0);
    other.position.z() += .08;
    CHECK(legacy.update({other}) == 1);
    CHECK_NEAR(legacy.armor(0).z(), legacy.armor(1).z(), 1e-10);
  }
  void testOutpost() {
    for (double speed : {-2.5, 2.5, 10.0, 0.0}) {
      pred::OutpostFilter filter;
      filter.initialize(outpostObservation(0, 0, speed));
      int count = 0;
      for (int step = 1; step < 450; ++step) {
        const double time = step / 60.;
        filter.predict(1 / 60.);
        std::vector<pred::ArmorObservation> values;
        for (int face = 0; face < 3; ++face) {
          const auto o = outpostObservation(time, face, speed);
          if (std::cos(o.yaw_rad) > .15) {
            values.push_back(o);
          }
        }
        // 同帧重复检测与错误类别不得重复更新同面。
        if (!values.empty()) {
          values.push_back(values.front());
        }
        count += filter.update(values);
        CHECK((filter.covariance() - filter.covariance().transpose()).norm()
              < 1e-10);
      }
      CHECK(count > 300);
      CHECK_NEAR(filter.state()[4], speed, .06);
      CHECK((filter.state().head<3>() - Vec3d(4, .3, .2)).norm() < .01);
      const auto future = filter.armor(1, .12);
      CHECK((future.head<3>()
             - outpostObservation(449 / 60. + .12, 1, speed).position)
                .norm()
            < .02);
      const Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 7, 7>> eigen(
          filter.covariance());
      CHECK(eigen.eigenvalues().minCoeff() > -1e-10);
      auto wrong = outpostObservation(449 / 60., 0, speed);
      wrong.class_id = 3;
      filter.predict(.01);
      CHECK(filter.update({wrong}) == 0);
      CHECK(rejects([&] { filter.armor(3); }));
    }
    pred::OutpostOptions bad;
    bad.gate_yaw_rad = 1.1;
    CHECK(rejects([&] { pred::OutpostFilter f(bad); }));
  }
  double phaseTruth(double t, bool large, double sign) {
    return .2
         + sign
               * (large
                      ? 1.3 * t
                            - .8 / 1.9 * (std::cos(1.9 * t + .4) - std::cos(.4))
                      : 1.0472 * t);
  }
  void testRuneMotion() {
    for (bool large : {false, true}) {
      for (double sign : {-1., 1.}) {
        pred::RuneMotionOptions options;
        options.large = large;
        pred::RuneMotion motion(options);
        for (int step = 0; step <= 480; ++step) {
          const double t = step / 60.;
          const int blade = (step / 55) % 5;
          const double raw = phaseTruth(t, large, sign) + blade * 2 * kPi / 5
                           + .003 * std::sin(17 * t);
          CHECK(motion.update(t, std::remainder(raw, 2 * kPi)));
        }
        CHECK(motion.ready());
        CHECK(motion.residual() < .02);
        CHECK_NEAR(motion.phase(8.15), phaseTruth(8.15, large, sign), .035);
        CHECK_NEAR(
            motion.speed(8),
            large ? sign * (1.3 + .8 * std::sin(1.9 * 8 + .4)) : sign * 1.0472,
            .06);
        const double before = motion.phase(8.1);
        CHECK(!motion.update(7, 0));
        CHECK(!motion.update(9, 0));
        CHECK_NEAR(motion.phase(8.1), before, 1e-12);
      }
    }
    // 高频相机不能因存储上限而缩短时间跨度到永远无法就绪。
    pred::RuneMotionOptions high_rate_options;
    high_rate_options.large = true;
    pred::RuneMotion high_rate(high_rate_options);
    for (int step = 0; step <= 1000; ++step) {
      const double t = step / 200.;
      CHECK(high_rate.update(t,
                             phaseTruth(t, true, 1) + .002 * std::sin(23 * t)));
    }
    CHECK(high_rate.ready());
    CHECK_NEAR(high_rate.phase(5.1), phaseTruth(5.1, true, 1), .035);
    pred::RuneMotionOptions invalid;
    invalid.window_s = 1;
    CHECK(rejects([&] { pred::RuneMotion m(invalid); }));
  }
  AutoAimInput inputAt(int index) {
    AutoAimInput input;
    input.image.header = {1000000000LL + index * 16666667LL,
                          static_cast<std::uint64_t>(index + 1), 1,
                          Frame::kCamera};
    input.image.width = 1280;
    input.image.height = 720;
    input.observer.header = input.image.header;
    input.observer.header.frame = Frame::kOdom;
    input.observer.status = DataStatus::kValid;
    input.observer.gimbal.header = input.image.header;
    input.observer.gimbal.header.frame = Frame::kBase;
    input.observer.gimbal.status = DataStatus::kValid;
    input.camera.calibrated = true;
    input.camera.intrinsics << 900, 0, 640, 0, 900, 360, 0, 0, 1;
    Eigen::Matrix3d r;
    r << 0, 0, 1, -1, 0, 0, 0, -1, 0;
    input.camera.camera_in_gimbal.orientation = r;
    return input;
  }
  ImagePoint project(const AutoAimInput& input, const Vec3d& point) {
    const auto& g = input.observer.gimbal;
    const Quaterniond r = input.observer.base_pose.orientation
                        * Eigen::AngleAxisd(g.yaw, Vec3d::UnitZ())
                        * Eigen::AngleAxisd(g.pitch, Vec3d::UnitY())
                        * Eigen::AngleAxisd(g.roll, Vec3d::UnitX());
    const Vec3d origin = input.observer.base_pose.position
                       + r * input.camera.camera_in_gimbal.position;
    const Vec3d optical =
        (r * input.camera.camera_in_gimbal.orientation).conjugate()
        * (point - origin);
    const Vec3d pixel = input.camera.intrinsics * optical / optical.z();
    return {pixel.x(), pixel.y()};
  }
  DetectionFrame outpostFrame(const AutoAimInput& input, double time,
                              int face = 0, double dz = 0) {
    DetectionFrame f;
    f.header = input.image.header;
    f.status = DataStatus::kValid;
    auto o = outpostObservation(time, face, 2.5);
    o.position.z() += dz;
    const Vec3d normal(std::cos(o.yaw_rad), std::sin(o.yaw_rad), 0);
    const Vec3d right = normal.cross(Vec3d::UnitZ()),
                down = normal.cross(right);
    DetectResult d;
    d.class_id = 6;
    d.color_id = 0;
    d.confidence = .95;
    for (const auto& p : std::array<Eigen::Vector2d, 4>{
             {{-.0675, -.0275},
              {-.0675, .0275},
              {.0675, .0275},
              {.0675, -.0275}}
    }) {
      d.keypoints.push_back(
          project(input, o.position + p.x() * right + p.y() * down));
    }
    f.detections.push_back(d);
    return f;
  }
  DetectionFrame runeFrame(const AutoAimInput& input, double angle) {
    DetectionFrame f;
    f.header = input.image.header;
    f.status = DataStatus::kValid;
    const Vec3d center(5, .2, .1), normal = Vec3d::UnitX();
    const Vec3d radial = std::cos(angle) * Vec3d::UnitZ()
                       + std::sin(angle) * normal.cross(Vec3d::UnitZ());
    const Vec3d down = -radial, right = down.cross(normal);
    DetectResult d;
    d.class_id = 0;
    d.kind = DetectionKind::kRune;
    d.confidence = .95;
    for (const auto& p : std::array<Eigen::Vector2d, 5>{
             {{0, -.85}, {-.15, -.7}, {0, 0}, {.15, -.7}, {0, -.55}}
    }) {
      d.keypoints.push_back(
          project(input, center + right * p.x() + down * p.y()));
    }
    f.detections.push_back(d);
    return f;
  }
  void testStaggeredProjection() {
    auto product =
        pure::autoaim::makeTrackerFactoryFor("outpost")->createTypedProduct();
    product->init();
    auto* tracker = dynamic_cast<ITracker*>(product.get());
    const double dz[] = {0, .12, -.08};
    unsigned observed = 0;
    TargetState result;
    for (int step = 0; step < 300; ++step) {
      auto input = inputAt(step);
      double time = step / 60.;
      int face = 0;
      for (int f = 1; f < 3; ++f) {
        if (std::cos(outpostObservation(time, f, 2.5).yaw_rad)
            > std::cos(outpostObservation(time, face, 2.5).yaw_rad)) {
          face = f;
        }
      }
      result = tracker->track(input, outpostFrame(input, time, face, dz[face]));
      if (result.outpost) {
        observed |= result.outpost->observed_face_mask;
      }
    }
    CHECK(observed == 7);
    CHECK(result.outpost.has_value());
    const auto& state = *result.outpost;
    CHECK_NEAR(state.center_position.z(), .2 + (.12 - .08) / 3, .01);
    for (int f = 0; f < 3; ++f) {
      CHECK_NEAR(state.armors[f].pose.position.z(), .2 + dz[f], .01);
      CHECK_NEAR(state.predicted_positions[f].z(), .2 + dz[f], .01);
      CHECK(state.armors[f].covariance(2, 2) > 0);
    }
  }
  void testProducts() {
    for (const std::string name : {"outpost", "rune_small", "rune_large"}) {
      auto product =
          pure::autoaim::makeTrackerFactoryFor(name)->createTypedProduct();
      auto* tracker = dynamic_cast<ITracker*>(product.get());
      auto input = inputAt(0);
      CHECK(rejects([&] { tracker->track(input, {}); }));
      product->init();
      TargetState result;
      for (int step = 0; step <= 150; ++step) {
        input = inputAt(step);
        input.observer.base_pose.position = {.05, -.1, .02};
        input.observer.gimbal.yaw = .03 * std::sin(step / 60.);
        input.observer.gimbal.pitch = .02;
        const bool large = name == "rune_large";
        const double t = step / 60.;
        const double angle = phaseTruth(t, large, 1);
        const auto frame = name == "outpost" ? outpostFrame(input, t)
                                             : runeFrame(input, angle);
        result = tracker->track(input, frame);
      }
      CHECK(result.tracking == TrackingState::kTracking);
      if (name == "outpost") {
        CHECK(result.outpost.has_value());
        CHECK((result.outpost->center_position - Vec3d(4, .3, .2)).norm()
              < .02);
        CHECK_NEAR(result.outpost->angular_speed_rps, 2.5, .1);
      } else {
        CHECK(result.rune && result.rune->motion_ready);
        CHECK((result.rune->center_position - Vec3d(5, .2, .1)).norm() < .02);
        const double a = phaseTruth(2.6, name == "rune_large", 1);
        const Vec3d future =
            Vec3d(5, .2, .1)
            + .7
                  * (std::cos(a) * Vec3d::UnitZ()
                     + std::sin(a) * Vec3d::UnitX().cross(Vec3d::UnitZ()));
        CHECK((result.rune->predicted_position - future).norm() < .04);
      }
      const TargetPredictionRequest request{result.header.stamp_ns, 10000000,
                                            21};
      const auto forecast = tracker->predict(request);
      CHECK(forecast.points.size() == 21);
      CHECK(forecast.track_id == result.track_id);
      CHECK(forecast.header.stamp_ns == result.header.stamp_ns);
      CHECK(
          (forecast.points.front().pose.position - result.pose.position).norm()
          < 1e-9);
      for (std::size_t k = 0; k < forecast.points.size(); ++k) {
        const double dt = k * .01;
        const auto& point = forecast.points[k];
        CHECK(point.stamp_ns
              == request.start_ns
                     + static_cast<Timestamp>(k) * request.step_ns);
        if (name == "outpost") {
          const auto& model = *result.outpost;
          const double a = model.phase_rad + model.selected_face * 2 * kPi / 3
                         + model.angular_speed_rps * dt;
          const Vec3d expected = model.center_position
                               - model.radius_m
                                     * Vec3d(std::cos(a), std::sin(a), 0);
          CHECK((point.pose.position - expected).norm() < 1e-9);
          const Vec3d velocity(
              model.radius_m * model.angular_speed_rps * std::sin(a),
              -model.radius_m * model.angular_speed_rps * std::cos(a), 0);
          CHECK((point.velocity - velocity).norm() < 1e-9);
        } else {
          const double a = phaseTruth(2.5 + dt, name == "rune_large", 1);
          const Vec3d expected =
              Vec3d(5, .2, .1)
              + .7
                    * (std::cos(a) * Vec3d::UnitZ()
                       + std::sin(a) * Vec3d::UnitX().cross(Vec3d::UnitZ()));
          CHECK((point.pose.position - expected).norm() < .04);
          CHECK_NEAR(
              (point.pose.position - result.rune->center_position).norm(), .7,
              1e-8);
        }
      }
      // 旋转目标的末点应区别于控制器原先的切线恒速外推。
      CHECK((forecast.points.back().pose.position - result.pose.position
             - result.velocity * .2)
                .norm()
            > .002);
      const auto again = tracker->predict(request);
      CHECK((again.points.back().pose.position
             - forecast.points.back().pose.position)
                .norm()
            < 1e-12);
      const auto delayed = tracker->predict(
          {request.start_ns + 5000000, request.step_ns, request.count});
      CHECK(delayed.points.front().stamp_ns == request.start_ns + 5000000);
      CHECK(delayed.header.stamp_ns == request.start_ns);
      CHECK(tracker->predict({result.valid_until_ns, 10000000, 1})
                .points.empty());
      auto solver_product = pure::autoaim::makeSolverFactoryFor("gimbal_mpc")
                                ->createTypedProduct();
      auto* solver = dynamic_cast<IAimSolver*>(solver_product.get());
      solver->init();
      const auto control_now = request.start_ns + 5000000;
      const auto control_prediction = tracker->predict(
          solver->predictionRequest(control_now));
      CHECK(
          solver->solve(control_prediction, input.observer, control_now).status
          == DataStatus::kValid);
      const auto id = result.track_id;
      // 重复帧、不同步检测、坏相机不能污染状态。
      auto frame = runeFrame(input, 0);
      CHECK(tracker->track(input, frame).tracking == TrackingState::kLost);
      input = inputAt(151);
      frame.header = input.image.header;
      frame.header.sequence++;
      CHECK(tracker->track(input, frame).tracking == TrackingState::kLost);
      frame.header = input.image.header;
      frame.status = DataStatus::kInvalid;
      result = tracker->track(input, frame);
      CHECK(result.tracking == TrackingState::kPredicting);
      input = inputAt(180);
      frame.header = input.image.header;
      CHECK(tracker->track(input, frame).tracking == TrackingState::kLost);
      input = inputAt(0);
      input.image.header.session++;
      frame = name == "outpost" ? outpostFrame(input, 0) : runeFrame(input, .2);
      result = tracker->track(input, frame);
      CHECK(result.track_id > id
            && result.tracking == TrackingState::kAcquiring);
      product->init();
      input = inputAt(0);
      if (name != "outpost") {
        frame = runeFrame(input, .2);
        frame.detections[0].class_id = 1;
        CHECK(tracker->track(input, frame).tracking == TrackingState::kLost);
        input = inputAt(1);
        frame = runeFrame(input, .2);
        frame.detections[0].kind = DetectionKind::kArmor;
        CHECK(tracker->track(input, frame).tracking == TrackingState::kLost);
      }
    }
  }
  void testRuneDecoder() {
    net::NetworkOptions options;
    options.model_path = "fake.onnx";
    options.model = net::ArmorModel::kRobotPilotsRuneV8;
    net::NetworkInput input;
    input.scale = .5;
    input.pad_y = 10;
    input.origin_width = 1280;
    input.origin_height = 720;
    net::Tensor tensor;
    tensor.shape = {1, 18, 3};
    tensor.values.assign(54, 0);
    for (int i = 0; i < 3; ++i) {
      tensor.values[i] = .9f;
      for (int p = 0; p < 5; ++p) {
        tensor.values[(3 + 3 * p) * 3 + i] = 50.f + p * 10 + (i == 2 ? 100 : 0);
        tensor.values[(4 + 3 * p) * 3 + i] = 60.f + p * 10;
        tensor.values[(5 + 3 * p) * 3 + i] = .95f;
      }
    }
    auto result = net::postprocess(tensor, input, options);
    CHECK(result.size() == 2);
    CHECK(result[0].point_count == 5);
    CHECK(result[0].color_id == -1);
    CHECK_NEAR(result[0].points[0][1], 100.0, 1e-6);
    tensor.values[5 * 3] = .1f;
    tensor.values[5 * 3 + 1] = .1f;
    CHECK(net::postprocess(tensor, input, options).size() == 1);
    tensor.shape = {1, 21, 3};
    CHECK(rejects([&] { net::postprocess(tensor, input, options); }));
  }

  class MockDetector final : public IDetector {
  public:
    void init() override {
    }
    double getFreq() const noexcept override {
      return 100;
    }
    DetectionFrame detect(const Image& image) override {
      DetectionFrame f;
      f.header = image.header;
      f.status = DataStatus::kValid;
      DetectResult d;
      d.kind = DetectionKind::kRune;
      d.class_id = 0;
      f.detections.push_back(d);
      return f;
    }
  };
  class MockTracker final : public ITracker {
  public:
    explicit MockTracker(int index) : index_(index) {
    }
    void init() override {
    }
    double getFreq() const noexcept override {
      return 100;
    }
    TargetState track(const AutoAimInput& input,
                      const DetectionFrame& frame) override {
      if (frame.header.sequence != input.image.header.sequence) {
        throw std::runtime_error("parallel frame identity mismatch");
      }
      if (index_ >= 2) {
        if (frame.detections.at(0).kind != DetectionKind::kRune) {
          throw std::runtime_error("parallel task domain mismatch");
        }
      }
      TargetState result;
      result.track_id = index_ + 1;
      return result;
    }

    TargetPrediction predict(
        const TargetPredictionRequest& request) const override {
      TargetPrediction result;
      result.track_id = index_ + 1;
      result.points.push_back({request.start_ns, {}, Vec3d::Zero()});
      return result;
    }

  private:
    int index_;
  };
  void testParallel() {
    std::array<std::unique_ptr<IAutoAimProduct>, 4> trackers;
    for (int i = 0; i < 4; ++i) {
      trackers[i] = std::make_unique<MockTracker>(i);
    }
    pure::autoaim::ParallelPredictors pipeline(
        std::move(trackers), std::make_unique<MockDetector>());
    auto input = inputAt(0);
    DetectionFrame frame;
    frame.header = input.image.header;
    CHECK(rejects([&] { pipeline.process(input, frame); }));
    pipeline.init();
    const auto result = pipeline.process(input, frame);
    CHECK(result.selected(AutoAimMode::kVehicle).track_id == 1);
    CHECK(result.selected(AutoAimMode::kOutpost).track_id
          == ((std::uint64_t{1} << 62) | 2));
    CHECK(result.selected(AutoAimMode::kSmallRune).track_id
          == ((std::uint64_t{2} << 62) | 3));
    CHECK(result.selected(AutoAimMode::kLargeRune).track_id
          == ((std::uint64_t{3} << 62) | 4));
    CHECK(rejects([&] { result.selected(static_cast<AutoAimMode>(255)); }));
    for (int i = 0; i < 4; ++i) {
      const auto mode = static_cast<AutoAimMode>(i);
      const auto prediction = pipeline.predict(
          mode, {input.image.header.stamp_ns, 10000000, 1});
      CHECK(prediction.track_id == result.selected(mode).track_id);
      CHECK(prediction.points.front().stamp_ns == input.image.header.stamp_ns);
    }
    CHECK(
        rejects([&] { pipeline.predict(static_cast<AutoAimMode>(255), {}); }));
  }
}  // namespace
int main() {
  pure_nav_test::run("outpost staggered projection", testStaggeredProjection);
  pure_nav_test::run("outpost independent heights", testStaggeredOutpost);
  pure_nav_test::run("outpost 120deg association, speed and covariance",
                     testOutpost);
  pure_nav_test::run("rune phase, CW/CCW, blade changes and sinusoid",
                     testRuneMotion);
  pure_nav_test::run("special target PnP, transforms and lifecycle",
                     testProducts);
  pure_nav_test::run("five-keypoint decoder and task identity",
                     testRuneDecoder);
  pure_nav_test::run("parallel same-frame dispatch and explicit selection",
                     testParallel);
  return pure_nav_test::summary();
}
