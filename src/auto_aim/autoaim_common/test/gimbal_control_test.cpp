#include <unistd.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include "autoaim_common/solver.hpp"
#include "gimbal/ballistics.hpp"
#include "gimbal/mpc_controller.hpp"
#include "gimbal/pid_controller.hpp"
#include "test_check.hpp"

namespace {
  using namespace pure::core;
  using namespace pure::autoaim;
  constexpr double kPi = 3.14159265358979323846;
  constexpr Timestamp kStep = 10000000;

  struct Scene {
    ObserverState observer;
    TargetState target;
    Timestamp now{1000000000};

    Scene() {
      observer.status = DataStatus::kValid;
      observer.header.frame = Frame::kMap;
      observer.gimbal.status = DataStatus::kValid;
      observer.gimbal.header.frame = Frame::kBase;
      target.header.frame = Frame::kMap;
      target.track_id = 1;
      target.tracking = TrackingState::kTracking;
      target.pose.position = {5, 1, 0.5};
      sync();
    }

    TargetPrediction predict(const TargetPredictionRequest& request) const {
      TargetPrediction prediction;
      prediction.header = target.header;
      prediction.track_id = target.track_id;
      prediction.tracking = target.tracking;
      prediction.valid_until_ns = target.valid_until_ns;
      for (std::size_t i = 0; i < request.count; ++i) {
        TargetPredictionPoint point;
        point.stamp_ns = request.start_ns
                       + static_cast<Timestamp>(i) * request.step_ns;
        point.pose = target.pose;
        point.pose.position +=
            target.velocity
            * (static_cast<double>(point.stamp_ns - target.header.stamp_ns)
               * 1e-9);
        point.velocity = target.velocity;
        prediction.points.push_back(point);
      }
      return prediction;
    }

    void sync() {
      observer.header.stamp_ns = now;
      observer.gimbal.header.stamp_ns = now;
      target.header.stamp_ns = now;
      target.valid_until_ns = now + 300000000;
    }
  };

  void testPid() {
    gimbal::PidOptions options;
    options.kp = 0;
    options.ki = 4;
    options.kd = 0;
    options.integral_limit_rps = 2;
    gimbal::PidController controller(options);
    // 积分累积到限速后保持有界，误差反向后立即解除饱和。
    for (int i = 0; i < 1000; ++i) {
      CHECK(std::abs(controller.step(1, 0, 0, .01, 1)) <= 1);
    }
    CHECK(controller.step(-1, 0, 0, .01, 1) < 1);
    controller.reset();
    CHECK_NEAR(controller.step(0, 0, 0, .01, 1), 0., 1e-12);
    CHECK(std::isnan(controller.step(0, 0, 0, 0, 1)));
    options.kp = 2;
    options.ki = 0;
    options.kd = .5;
    gimbal::PidController damped(options);
    CHECK_NEAR(damped.step(.1, .2, .1, .01, 10), .45, 1e-12);
  }

  void testMpc() {
    gimbal::MpcOptions options;
    gimbal::MpcController controller(options);
    std::vector<gimbal::AxisReference> refs(options.horizon, {.5, 0});
    auto result = controller.step(0, refs, 1);
    CHECK(result.valid);
    CHECK(result.rate_rps > 0 && result.rate_rps <= 1);
    CHECK(result.residual <= options.tolerance);
    controller.reset();
    const auto fresh = controller.step(0, refs, 1);
    CHECK_NEAR(fresh.rate_rps, result.rate_rps, 1e-10);
    refs.assign(options.horizon, {0, 0});
    controller.reset();
    CHECK_NEAR(controller.step(0, refs, 1).rate_rps, 0., 1e-12);
    // 即使当前位置命中目标，正在正向运动也必须主动减速。
    CHECK(controller.step(1, refs, 2).rate_rps < 0);
    refs.back().angle_rad = std::numeric_limits<double>::quiet_NaN();
    CHECK(!controller.step(0, refs, 1).valid);
    refs.assign(options.horizon, {.5, 0});
    options.iterations = 1;
    options.tolerance = 1e-15;
    gimbal::MpcController insufficient(options);
    CHECK(!insufficient.step(0, refs, 10).valid);

    // 以独立的两步模型网格搜索核对 QP 首步解，防止只有闭环方向正确。
    options = gimbal::MpcOptions{};
    options.horizon = 2;
    options.step_s = .05;
    gimbal::MpcController short_horizon(options);
    refs = {
        {.03, .1},
        {.04, .1}
    };
    result = short_horizon.step(.2, refs, .5);
    CHECK(result.valid);
    double best_cost = std::numeric_limits<double>::infinity();
    double best_first = 0;
    for (int first = -100; first <= 100; ++first) {
      for (int second = -100; second <= 100; ++second) {
        const std::array<double, 2> u{first * .005, second * .005};
        double q = 0, v = .2, previous = 0, cost = 0;
        for (int k = 0; k < 2; ++k) {
          const double a = std::exp(-options.step_s / options.response_time_s);
          q += options.response_time_s * (1 - a) * v
             + (options.step_s - options.response_time_s * (1 - a)) * u[k];
          v = a * v + (1 - a) * u[k];
          const double weight = k == 1 ? options.terminal_weight : 1;
          cost += weight
                    * (options.angle_weight * std::pow(q - refs[k].angle_rad, 2)
                       + options.rate_weight
                             * std::pow(v - refs[k].rate_rps, 2))
                + options.effort_weight * u[k] * u[k]
                + options.slew_weight * std::pow(u[k] - previous, 2);
          previous = u[k];
        }
        if (cost < best_cost) {
          best_cost = cost;
          best_first = u[0];
        }
      }
    }
    CHECK_NEAR(result.rate_rps, best_first, .008);
  }

  void testClosedLoop() {
    for (const auto name : {"gimbal_pid", "gimbal_mpc"}) {
      auto product = makeSolverFactoryFor(name)->createTypedProduct();
      auto* controller = dynamic_cast<IAimSolver*>(product.get());
      CHECK(controller != nullptr);
      controller->init();
      Scene s;
      const double yaw_ref = std::atan2(1., 5.);
      const double pitch_ref = std::atan2(.5, std::hypot(5., 1.));
      const double decay = std::exp(-.01 / .04);
      // 用包含实际速度惯性的双轴对象闭环，而不是把指令直接当角度。
      for (int i = 0; i < 600; ++i) {
        s.sync();
        const auto out = controller->solve(
            s.predict(controller->predictionRequest(s.now)), s.observer, s.now);
        CHECK(out.status == DataStatus::kValid);
        CHECK(out.control_mode == AimControlMode::kVelocity);
        CHECK(std::abs(out.yaw_rate_rps) <= 6);
        CHECK(std::abs(out.pitch_rate_rps) <= 4);
        CHECK(out.valid_until_ns > s.now
              && out.valid_until_ns <= s.target.valid_until_ns);
        auto& g = s.observer.gimbal;
        g.yaw += .04 * (1 - decay) * g.yaw_rate_rps
               + (.01 - .04 * (1 - decay)) * out.yaw_rate_rps;
        g.pitch += .04 * (1 - decay) * g.pitch_rate_rps
                 + (.01 - .04 * (1 - decay)) * out.pitch_rate_rps;
        g.yaw_rate_rps = decay * g.yaw_rate_rps
                       + (1 - decay) * out.yaw_rate_rps;
        g.pitch_rate_rps = decay * g.pitch_rate_rps
                         + (1 - decay) * out.pitch_rate_rps;
        s.now += kStep;
      }
      CHECK_NEAR(s.observer.gimbal.yaw, yaw_ref, .006);
      CHECK_NEAR(s.observer.gimbal.pitch, pitch_ref, .006);
      // 随后跟随移动靶，检查速度前馈和滚动预测的持续跟踪误差。
      s.target.velocity = {0, .6, .2};
      for (int i = 0; i < 300; ++i) {
        s.sync();
        const auto out = controller->solve(
            s.predict(controller->predictionRequest(s.now)), s.observer, s.now);
        CHECK(out.status == DataStatus::kValid);
        auto& g = s.observer.gimbal;
        g.yaw += .01 * out.yaw_rate_rps;
        g.pitch += .01 * out.pitch_rate_rps;
        g.yaw_rate_rps = out.yaw_rate_rps;
        g.pitch_rate_rps = out.pitch_rate_rps;
        s.target.pose.position += .01 * s.target.velocity;
        s.now += kStep;
      }
      CHECK_NEAR(s.observer.gimbal.yaw,
                 std::atan2(s.target.pose.position.y(), 5.), .02);
      CHECK_NEAR(s.observer.gimbal.pitch,
                 std::atan2(s.target.pose.position.z(),
                            s.target.pose.position.head<2>().norm()),
                 .02);
    }
  }

  void testContracts() {
    for (const auto name : {"gimbal_pid", "gimbal_mpc"}) {
      auto factory = makeSolverFactoryFor(name);
      auto product = factory->createTypedProduct();
      auto* controller = dynamic_cast<IAimSolver*>(product.get());
      Scene s;
      s.observer.gimbal.yaw = kPi - .01;
      s.target.pose.position = {-5, -.05, 0};
      auto out = controller->solve(
          s.predict(controller->predictionRequest(s.now)), s.observer, s.now);
      CHECK(out.status == DataStatus::kValid);
      CHECK(out.yaw_rate_rps > 0 && out.yaw_rate_rps < 1);
      // 各种失效输入必须返回零速，失效后恢复的结果等同新实例。
      for (int failure = 0; failure < 15; ++failure) {
        Scene bad;
        bad.now += (failure + 1) * 3 * kStep;
        bad.sync();
        switch (failure) {
          case 0:
            bad.target.tracking = TrackingState::kLost;
            break;
          case 1:
            bad.target.valid_until_ns = bad.now - 1;
            break;
          case 2:
            bad.observer.gimbal.status = DataStatus::kInvalid;
            break;
          case 3:
            bad.observer.header.frame = Frame::kOdom;
            break;
          case 4:
            bad.observer.gimbal.header.frame = Frame::kMap;
            break;
          case 5:
            bad.observer.gimbal.header.stamp_ns -= 1;
            break;
          case 6:
            bad.target.header.stamp_ns = bad.now + 1;
            break;
          case 7:
            bad.observer.header.stamp_ns -= 200000000;
            bad.observer.gimbal.header.stamp_ns = bad.observer.header.stamp_ns;
            break;
          case 8:
            bad.target.pose.position.x() =
                std::numeric_limits<double>::infinity();
            break;
          case 9:
            bad.observer.base_pose.orientation.coeffs().setZero();
            break;
          case 10:
            bad.observer.gimbal.yaw_rate_rps =
                std::numeric_limits<double>::quiet_NaN();
            break;
          case 11:
            bad.target.pose.position = {0, 0, 2};
            break;
          case 12:
            bad.observer.status = DataStatus::kInvalid;
            break;
          case 13:
            bad.target.velocity.z() = std::numeric_limits<double>::quiet_NaN();
            break;
          case 14:
            bad.target.header.stamp_ns -= 200000000;
            break;
        }
        out = controller->solve(
            bad.predict(controller->predictionRequest(bad.now)), bad.observer,
            bad.now);
        CHECK(out.status == DataStatus::kInvalid);
        CHECK_NEAR(out.yaw_rate_rps, 0., 0.);
        CHECK_NEAR(out.pitch_rate_rps, 0., 0.);
        Scene good;
        good.now = bad.now + kStep;
        good.sync();
        auto clean = factory->createTypedProduct();
        clean->init();
        auto expected =
            dynamic_cast<IAimSolver*>(clean.get())
                ->solve(good.predict(controller->predictionRequest(good.now)),
                        good.observer, good.now);
        out = controller->solve(
            good.predict(controller->predictionRequest(good.now)),
            good.observer, good.now);
        CHECK(out.status == DataStatus::kValid);
        CHECK_NEAR(out.yaw_rate_rps, expected.yaw_rate_rps, 1e-10);
      }
      controller->init();
      s = Scene();
      controller->solve(s.predict(controller->predictionRequest(s.now)),
                        s.observer, s.now);
      CHECK(controller
                ->solve(s.predict(controller->predictionRequest(s.now)),
                        s.observer, s.now)
                .status
            == DataStatus::kInvalid);
      for (int identity = 0; identity < 6; ++identity) {
        s.now += kStep;
        s.sync();
        controller->solve(s.predict(controller->predictionRequest(s.now)),
                          s.observer, s.now);
        s.now += kStep;
        s.sync();
        if (identity == 0) {
          ++s.target.track_id;
        }
        if (identity == 1) {
          ++s.target.header.session;
        }
        if (identity == 2) {
          ++s.observer.header.session;
        }
        if (identity == 3) {
          ++s.observer.gimbal.header.session;
        }
        if (identity == 4) {
          s.now += 200000000;
          s.sync();
        }
        if (identity == 5) {
          s.target.header.frame = Frame::kOdom;
          s.observer.header.frame = Frame::kOdom;
        }
        auto clean = factory->createTypedProduct();
        clean->init();
        const auto expected =
            dynamic_cast<IAimSolver*>(clean.get())
                ->solve(s.predict(controller->predictionRequest(s.now)),
                        s.observer, s.now);
        out = controller->solve(s.predict(controller->predictionRequest(s.now)),
                                s.observer, s.now);
        CHECK_NEAR(out.yaw_rate_rps, expected.yaw_rate_rps, 1e-10);
        CHECK_NEAR(out.pitch_rate_rps, expected.pitch_rate_rps, 1e-10);
      }
      // 非平凡车体旋转/安装平移由几何链统一处理；年龄限制缩短输出有效期。
      s = Scene();
      controller->init();
      s.observer.base_pose.orientation = Eigen::AngleAxisd(kPi / 2,
                                                           Vec3d::UnitZ());
      s.target.pose.position = {0, 5, 0};
      s.now += 90000000;
      out = controller->solve(s.predict(controller->predictionRequest(s.now)),
                              s.observer, s.now);
      CHECK(out.status == DataStatus::kValid);
      CHECK_NEAR(out.yaw_rad, 0., 1e-12);
      CHECK(out.valid_until_ns <= s.observer.header.stamp_ns + 100000000);
    }
  }

  void testPredictionConsumption() {
    for (const auto name : {"gimbal_pid", "gimbal_mpc"}) {
      auto product = makeSolverFactoryFor(name)->createTypedProduct();
      auto* controller = dynamic_cast<IAimSolver*>(product.get());
      Scene s;
      s.target.pose.position = {5, 0, 0};
      s.target.valid_until_ns = s.now + 300000000;
      const auto request = controller->predictionRequest(s.now);
      CHECK(request.count == (std::string(name) == "gimbal_pid" ? 1 : 21));
      auto prediction = s.predict({s.now, 10000000, 21});
      // 当前位置、速度完全一致，未来曲线左右相反。只有真正读取未来点才会改变指令。
      for (std::size_t k = 1; k < prediction.points.size(); ++k) {
        const double t = static_cast<double>(k) * .01;
        prediction.points[k].pose.position.y() = 8 * t * t;
        prediction.points[k].velocity.y() = 16 * t;
      }
      const auto original = prediction;
      const auto positive = controller->solve(prediction, s.observer, s.now);
      CHECK(positive.status == DataStatus::kValid);
      CHECK_NEAR(positive.yaw_rad, 0., 1e-12);
      controller->init();
      for (auto& point : prediction.points) {
        point.pose.position.y() *= -1;
        point.velocity.y() *= -1;
      }
      const auto negative = controller->solve(prediction, s.observer, s.now);
      CHECK(negative.status == DataStatus::kValid);
      if (std::string(name) == "gimbal_pid") {
        CHECK_NEAR(positive.yaw_rate_rps, 0., 1e-12);
        CHECK_NEAR(negative.yaw_rate_rps, 0., 1e-12);
      } else {
        CHECK(positive.yaw_rate_rps > .01);
        CHECK(negative.yaw_rate_rps < -.01);
      }
      CHECK(prediction.points.size() == original.points.size());
      // 只消费 const 序列；MPC 拒绝不足、错步长、未来坏值及超出有效期的预测。
      for (int failure = 0; failure < 6; ++failure) {
        controller->init();
        auto bad = original;
        if (failure == 0) {
          bad.points.clear();
        }
        if (failure == 1) {
          bad.points.front().stamp_ns -= 1;
        }
        if (failure == 2) {
          bad.points.pop_back();
        }
        if (failure == 3) {
          bad.points.back().stamp_ns += 1;
        }
        if (failure == 4) {
          bad.points.back().velocity.x() =
              std::numeric_limits<double>::quiet_NaN();
        }
        if (failure == 5) {
          bad.valid_until_ns = s.now + 100000000;
        }
        const auto out = controller->solve(bad, s.observer, s.now);
        const bool invalid = failure < 2 || std::string(name) == "gimbal_mpc";
        CHECK(out.status
              == (invalid ? DataStatus::kInvalid : DataStatus::kValid));
        if (invalid) {
          CHECK_NEAR(out.yaw_rate_rps, 0., 0.);
        }
      }
    }
  }

  void testBallistics() {
    using namespace pure::autoaim::gimbal;
    BallisticOptions options;
    options.initial_speed_mps = 20.;
    options.gravity_mps2 = 9.8;
    options.max_flight_time_s = 1.;
    options.search_step_s = .002;
    std::vector<BallisticSample> samples;
    for (int i = 0; i <= 500; ++i) {
      samples.push_back({
          i * .002, {5., 0., 0.}
      });
    }
    const auto stationary = solve(samples, {0., 0., -9.8}, options);
    CHECK(stationary.valid);
    const Vec3d gravity(0., 0., -9.8);
    const auto direction = [](const BallisticSolution& solution) {
      return Vec3d(std::cos(solution.pitch_rad) * std::cos(solution.yaw_rad),
                   std::cos(solution.pitch_rad) * std::sin(solution.yaw_rad),
                   std::sin(solution.pitch_rad));
    };
    const double t = stationary.flight_time_s;
    const Vec3d impact = .5 * gravity * t * t
                       + options.initial_speed_mps * t * direction(stationary);
    CHECK((impact - Vec3d(5., 0., 0.)).norm() < 1e-6);
    CHECK(stationary.pitch_rad > 0.);
    samples.clear();
    for (int i = 0; i <= 500; ++i) {
      const double time = i * .002;
      samples.push_back({
          time, {5., time, 0.}
      });
    }
    const auto moving = solve(samples, gravity, options);
    CHECK(moving.valid);
    const double moving_t = moving.flight_time_s;
    const Vec3d moving_impact = .5 * gravity * moving_t * moving_t
                              + options.initial_speed_mps * moving_t
                                    * direction(moving);
    CHECK((moving_impact - Vec3d(5., moving_t, 0.)).norm() < 1e-6);
    options.initial_speed_mps = 5.;
    CHECK(!solve(samples, gravity, options).valid);
    options.initial_speed_mps = 20.;
    samples.resize(10);
    CHECK(!solve(samples, gravity, options).valid);
    options.launch_latency_s = .5;
    samples.clear();
    for (int i = 0; i <= 500; ++i) {
      const double time = i * .002;
      samples.push_back({
          time, {5., 0., 0.}
      });
    }
    const auto delayed = solve(samples, gravity, options);
    CHECK(delayed.valid
          && std::abs(delayed.flight_time_s - stationary.flight_time_s) < 1e-6);
  }

  void testBallisticSolver() {
    auto product =
        makeSolverFactoryFor("gimbal_ballistic")->createTypedProduct();
    auto* solver = dynamic_cast<IAimSolver*>(product.get());
    CHECK(solver != nullptr);
    solver->init();
    Scene s;
    s.target.pose.position = {5., 0., 0.};
    s.target.velocity.setZero();
    s.observer.gimbal.yaw = 0.;
    s.observer.gimbal.pitch = 0.;
    s.sync();
    s.target.valid_until_ns = s.now + 1000000000;
    const auto request = solver->predictionRequest(s.now);
    CHECK(request.start_ns == s.now && request.count == 81);
    auto prediction = s.predict(request);
    const auto unaligned = solver->solve(prediction, s.observer, s.now);
    CHECK(unaligned.status == DataStatus::kValid
          && unaligned.control_mode == AimControlMode::kPosition
          && unaligned.flight_time_s > 0. && unaligned.pitch_rad > 0.
          && !unaligned.fire_authorized);
    s.observer.gimbal.yaw = unaligned.yaw_rad;
    s.observer.gimbal.pitch = unaligned.pitch_rad;
    const auto aligned = solver->solve(prediction, s.observer, s.now);
    CHECK(aligned.status == DataStatus::kValid && aligned.fire_authorized);
    CHECK_NEAR(aligned.flight_time_s, unaligned.flight_time_s, 1e-9);
    prediction.lidar_assisted = true;
    CHECK(!solver->solve(prediction, s.observer, s.now).fire_authorized);
    prediction.lidar_assisted = false;
    s.observer.gimbal.yaw = unaligned.yaw_rad + .1;
    CHECK(!solver->solve(prediction, s.observer, s.now).fire_authorized);
    s.observer.gimbal.yaw = unaligned.yaw_rad;
    s.observer.gimbal.header.stamp_ns = s.now - 200000000;
    CHECK(!solver->solve(prediction, s.observer, s.now).fire_authorized);
    s.observer.gimbal.header.stamp_ns = s.now;
    prediction.header.stamp_ns = s.now - 300000000;
    CHECK(!solver->solve(prediction, s.observer, s.now).fire_authorized);
    prediction.header.stamp_ns = s.now;
    prediction.valid_until_ns = s.now + 100000000;
    const auto short_prediction = solver->solve(prediction, s.observer, s.now);
    CHECK(short_prediction.status == DataStatus::kValid
          && short_prediction.flight_time_s == 0.
          && !short_prediction.fire_authorized);
    prediction.valid_until_ns = s.now + 1000000000;
    prediction.tracking = TrackingState::kLost;
    CHECK(solver->solve(prediction, s.observer, s.now).status
          == DataStatus::kInvalid);

    Scene moving;
    moving.target.pose.position = {5., 0., 0.};
    moving.target.velocity = {0., 1., 0.};
    moving.sync();
    moving.target.valid_until_ns = moving.now + 1000000000;
    const auto moving_prediction = moving.predict(
        solver->predictionRequest(moving.now));
    const auto intercept = solver->solve(moving_prediction, moving.observer,
                                         moving.now);
    CHECK(intercept.status == DataStatus::kValid && intercept.yaw_rad > 0.
          && intercept.flight_time_s > unaligned.flight_time_s);
  }

  void testBallisticConfig() {
    const auto path = std::filesystem::temp_directory_path()
                    / ("ballistic-config-" + std::to_string(getpid())
                       + ".yaml");
    std::ifstream input(defaultSolverConfigPath("gimbal_ballistic"));
    std::ostringstream buffer;
    buffer << input.rdbuf();
    const auto text = buffer.str();
    std::ofstream(path) << text;
    auto product = makeSolverFactory(path)->createTypedProduct();
    CHECK(dynamic_cast<IAimSolver*>(product.get()) != nullptr);
    const auto reject = [&](const std::string& from, const std::string& to) {
      std::string source = text;
      const auto position = source.find(from);
      CHECK(position != std::string::npos);
      source.replace(position, from.size(), to);
      std::ofstream(path) << source;
      bool rejected = false;
      try {
        (void)makeSolverFactory(path);
      } catch (const std::invalid_argument&) {
        rejected = true;
      }
      CHECK(rejected);
    };
    reject("initial_speed_mps: 25.0", "initial_speed_mps: -1");
    reject("max_flight_time_s: 0.8", "max_flight_time_s: 3.0");
    reject("launch_latency_s: 0.0", "launch_latency_s: 1.5");
    reject("fire_tolerance_rad: 0.01", "fire_tolerance_rad: 1.0");
    std::filesystem::remove(path);
  }

  void testConfig() {
    const auto path = std::filesystem::temp_directory_path()
                    / ("gimbal-config-" + std::to_string(getpid()) + ".yaml");
    for (const auto name : {"gimbal_pid", "gimbal_mpc"}) {
      std::ifstream input(defaultSolverConfigPath(name));
      std::ostringstream buffer;
      buffer << input.rdbuf();
      const auto text = buffer.str();
      const auto reject = [&](std::string source, const std::string& from,
                              const std::string& to) {
        const auto position = source.find(from);
        CHECK(position != std::string::npos);
        source.replace(position, from.size(), to);
        std::ofstream(path) << source;
        bool rejected = false;
        try {
          (void)makeSolverFactory(path);
        } catch (const std::invalid_argument&) {
          rejected = true;
        }
        CHECK(rejected);
      };
      reject(text, "max_yaw_rate_rps: 6.0", "max_yaw_rate_rps: -1");
      reject(text, "max_feedback_age_s: 0.1", "max_feedback_age_s: .nan");
      reject(text, "reset_interval_s: 0.1", "reset_interval_s: 0.001");
      if (std::string(name) == "gimbal_pid") {
        reject(text, "kp: 8.0", "kp: -1");
        reject(text, "integral_limit_rps: 1.0", "unknown_gain: 1.0");
      } else {
        reject(text, "horizon: 20", "horizon: 1000");
        reject(text, "step_s: 0.01", "step_s: 0.02");
        reject(text, "effort_weight: 0.05", "effort_weight: 0");
        reject(text, "iterations: 300", "iterations: 0");
      }
    }
    std::filesystem::remove(path);
  }
}  // namespace

int main() {
  pure_nav_test::run("gimbal PID anti-windup and damping", testPid);
  pure_nav_test::run("gimbal MPC bounded optimization and failure", testMpc);
  pure_nav_test::run("gimbal dual-axis closed-loop tracking", testClosedLoop);
  pure_nav_test::run("gimbal input validity and lifecycle", testContracts);
  pure_nav_test::run("predictor sequence consumption and coverage",
                     testPredictionConsumption);
  pure_nav_test::run("ballistic interception math", testBallistics);
  pure_nav_test::run("ballistic solver and fire authorization",
                     testBallisticSolver);
  pure_nav_test::run("ballistic configuration", testBallisticConfig);
  pure_nav_test::run("gimbal controller configuration", testConfig);
  return pure_nav_test::summary();
}
