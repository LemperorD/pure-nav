#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>

#include "config/yaml.hpp"
#include "mpc_controller/mpc.hpp"
#include "nav_common/controller.hpp"
#include "pid_controller/tracking.hpp"
#include "recovery.hpp"
#include "terrain_guard.hpp"

namespace pure::controller {
  namespace {
    using namespace core;
    using namespace navigation::detail;
    constexpr double kYawAccelerationRps2 = 4.;
    const double kPi = std::acos(-1.);

    struct VelocityInterval {
      std::size_t index;
      Timestamp until_ns;
    };

    // 时间按单调时钟的纳秒精度比较，避免恰好换段时浮点秒舍入到上一段。
    std::optional<VelocityInterval> velocityInterval(const ControlInput& in) {
      const auto& route = in.trajectory;
      const auto& points = route.waypoints;
      const auto start = route.header.stamp_ns;
      if (start < 0 || in.state.tracked_frame != Frame::kBase
          || route.header.session != in.state.header.session
          || !route.goal_position || !route.goal_position->allFinite()
          || points.front().time_from_start_s != 0.) {
        return std::nullopt;
      }
      std::optional<VelocityInterval> current;
      Timestamp previous = start;
      for (std::size_t i = 1; i < points.size(); ++i) {
        const auto& v = points[i - 1].linear_velocity;
        const double offset = std::round(points[i].time_from_start_s * 1e9);
        if (v.z() != 0. || v.norm() > in.robot.max_speed_mps + 1e-9
            || offset >= std::numeric_limits<Timestamp>::max() - start) {
          return std::nullopt;
        }
        const auto end = start + static_cast<Timestamp>(offset);
        if (end <= previous) {
          return std::nullopt;
        }
        if (previous <= in.now_ns && in.now_ns < end) {
          current = VelocityInterval{i - 1, end};
        }
        previous = end;
      }
      return current;
    }

    std::vector<double> pathNormalHeadings(const Trajectory& route) {
      const auto& points = route.waypoints;
      double heading = yaw(points.back().pose);
      std::vector<double> headings(points.size(), heading);
      bool found_direction = false;
      // Use the outgoing segment at each waypoint. Repeated planar points
      // borrow the next usable heading, and the tail uses the incoming one.
      for (std::size_t i = points.size() - 1; i > 0; --i) {
        const Vec3d delta = points[i].pose.position
                          - points[i - 1].pose.position;
        if (delta.head<2>().norm() > 1e-9) {
          heading = std::atan2(delta.y(), delta.x()) + kPi / 2;
          if (!found_direction) {
            std::fill(headings.begin() + i, headings.end(), heading);
            found_direction = true;
          }
        }
        headings[i - 1] = heading;
      }
      return headings;
    }

    struct Config {
      double frequency, lookahead, tolerance;
      double kp, ki, kd, rkp, rki, rkd;
      Timestamp validity, cell_age;
      bool mpc_enabled{false};
      mpc::Options mpc_options{};
    };
    class Controller final : public IControl {
    public:
      explicit Controller(Config config)
          : c_(config),
            solver_(config.mpc_options),
            pid_({c_.kp, c_.ki, c_.kd}, {c_.rkp, c_.rki, c_.rkd},
                 1 / c_.frequency) {
      }
      void init() override {
        reset();
        last_now_.reset();
        task_.reset();
        recovery_started_.reset();
        motion_mode_ = ChassisMotionMode::kPathNormal;
        initialized_ = true;
      }
      double getFreq() const noexcept override {
        return c_.frequency;
      }
      ControlAlgorithm getCtrlAlg() const noexcept override {
        return c_.mpc_enabled ? ControlAlgorithm::kMpc : ControlAlgorithm::kPid;
      }
      ChassisCommand control(const ControlInput& in) override {
        if (!initialized_) {
          throw std::logic_error("controller must be initialized");
        }
        ChassisCommand out;
        out.header = in.state.header;
        out.header.stamp_ns = in.now_ns;
        out.header.frame = Frame::kBase;
        out.status = DataStatus::kInvalid;
        auto invalid = [&]() {
          reset();
          out.valid_until_ns = 0;
          return out;
        };
        const auto& route = in.trajectory;
        const auto& g = in.terrain.surface;
        const double tolerance = in.goal_position_tolerance_m.value_or(
            c_.tolerance);
        if (!std::isfinite(in.dt_s) || in.dt_s <= 0 || in.dt_s > 1
            || !in.motion.valid() || !std::isfinite(tolerance) || tolerance < 0
            || !snapshotValid(in.state, in.terrain, in.robot, in.now_ns)
            || (last_now_ && in.now_ns <= *last_now_)
            || (route.status != PlanStatus::kReady
                && route.status != PlanStatus::kArrived)
            || !fresh(route.header, route.valid_until_ns, in.now_ns)
            || route.header.frame != in.state.header.frame
            || route.terrain_sequence != g.header.sequence
            || route.terrain_session != g.header.session
            || (route.translation != TranslationMode::kTrackTrajectory
                && route.translation != TranslationMode::kTimedVelocity)
            || route.waypoints.empty()) {
          return invalid();
        }
        // A runtime stop may skip this product. Discard history across that
        // gap instead of resuming from a yaw rate the chassis no longer uses.
        if (last_now_ && (in.now_ns - *last_now_) * 1e-9 > in.dt_s + 1e-6) {
          reset();
        }
        last_now_ = in.now_ns;
        if (!task_ || *task_ != route.task_id) {
          reset();
          task_ = route.task_id;
        }
        TerrainGuard guard(g, in.robot, in.now_ns, c_.cell_age, true);
        if (route.recovering) {
          reset();
          if (route.translation != TranslationMode::kTrackTrajectory
              || route.waypoints.size() != 2
              || !poseValid(route.waypoints.front().pose)
              || !poseValid(route.waypoints.back().pose)) {
            return invalid();
          }
          const auto exit = recoveryExit(g, in.robot, in.now_ns, c_.cell_age,
                                         in.state.pose.position);
          if (!exit) {
            return invalid();
          }
          const core::Vec3d target_delta = route.waypoints.back().pose.position
                                         - in.state.pose.position;
          const core::Vec3d escape_delta = *exit - in.state.pose.position;
          if (target_delta.head<2>().norm() < 1e-6
              || target_delta.normalized().dot(escape_delta.normalized())
                     < .95) {
            return invalid();
          }
          if (!recovery_started_) {
            recovery_started_ = in.now_ns;
            recovery_origin_ = in.state.pose.position;
          }
          if (in.now_ns - *recovery_started_ > 8000000000LL
              || (in.state.pose.position - recovery_origin_).norm() > 1.) {
            return invalid();
          }
          const double horizon = std::max({in.dt_s, c_.validity * 1e-9, .3});
          const double speed = std::min({kRecoverySpeedMps,
                                         in.robot.max_speed_mps,
                                         escape_delta.norm() / horizon});
          const core::Vec3d world = escape_delta.normalized() * speed;
          const double angle = yaw(in.state.pose);
          out.linear_velocity = {
              std::cos(angle) * world.x() + std::sin(angle) * world.y(),
              -std::sin(angle) * world.x() + std::cos(angle) * world.y(), 0};
          out.valid_until_ns = std::min(
              {in.now_ns + c_.validity, in.state.valid_until_ns,
               route.valid_until_ns, g.valid_until_ns});
          out.status = DataStatus::kValid;
          return out;
        }
        double previous_time = -1;
        for (std::size_t i = 0; i < route.waypoints.size(); ++i) {
          const auto& p = route.waypoints[i];
          if (!poseValid(p.pose) || !p.linear_velocity.allFinite()
              || !std::isfinite(p.yaw_rate_rps)
              || !std::isfinite(p.time_from_start_s) || p.time_from_start_s < 0
              || (i && p.time_from_start_s <= previous_time)
              || !guard.point(p.pose.position.x(), p.pose.position.y())) {
            return invalid();
          }
          if (i
              && !guard.segment(route.waypoints[i - 1].pose.position,
                                p.pose.position)) {
            return invalid();
          }
          previous_time = p.time_from_start_s;
        }
        const auto& pose = in.state.pose;
        if (!guard.point(pose.position.x(), pose.position.y())) {
          return invalid();
        }
        recovery_started_.reset();
        out.valid_until_ns = std::min({in.now_ns + c_.validity,
                                       in.state.valid_until_ns,
                                       route.valid_until_ns, g.valid_until_ns});
        std::optional<VelocityInterval> interval;
        if (route.translation == TranslationMode::kTimedVelocity) {
          interval = velocityInterval(in);
          if (!interval) {
            return invalid();
          }
          out.valid_until_ns = std::min(out.valid_until_ns, interval->until_ns);
        }
        if (translation_mode_ != route.translation) {
          // 切换平移来源时清除旧跟踪误差，保留角速度限幅的连续性。
          pid_.reset();
          solver_.reset();
          translation_mode_ = route.translation;
        }
        if (motion_mode_ != in.motion.mode) {
          // Keep position tracking and the last angular command continuous.
          pid_.resetHeading();
          solver_.resetHeading();
          motion_mode_ = in.motion.mode;
        }
        const bool spinning = motion_mode_ == ChassisMotionMode::kSpin;
        const bool arrived = route.status == PlanStatus::kArrived;
        const auto& destination = route.waypoints.back().pose;
        const Vec3d& goal = interval ? *route.goal_position
                                     : destination.position;
        const double distance = (goal - pose.position).head<2>().norm();
        const bool at_goal = arrived || distance <= tolerance;
        const double spin_rate = spinning
                                   ? limitedYawRate(in, in.motion.spin_rate_rps)
                                   : 0.;
        if (arrived || (spinning && at_goal)) {
          out.yaw_rate_rps = spinning ? spin_rate : limitedYawRate(in, 0.);
          previous_yaw_rate_ = out.yaw_rate_rps;
          out.status = DataStatus::kValid;
          return out;
        }

        std::size_t nearest = interval ? interval->index : 0;
        Vec3d delta = Vec3d::Zero();
        if (!interval) {
          // 仅位置跟踪会驶向前视点。速度模式沿各段执行，弯道上的前视弦
          // 可能穿越内侧障碍，与实际速度的扫掠区域无关。
          for (std::size_t i = 1; i < route.waypoints.size(); ++i) {
            if ((route.waypoints[i].pose.position - pose.position).squaredNorm()
                < (route.waypoints[nearest].pose.position - pose.position)
                      .squaredNorm()) {
              nearest = i;
            }
          }
          std::size_t target = nearest;
          while (target + 1 < route.waypoints.size()
                 && (route.waypoints[target].pose.position - pose.position)
                            .head<2>()
                            .norm()
                        < c_.lookahead) {
            ++target;
          }
          delta = route.waypoints[target].pose.position - pose.position;
          if (!guard.segment(pose.position,
                             route.waypoints[target].pose.position)) {
            return invalid();
          }
        }
        const double heading = yaw(pose);
        const double goal_heading = yaw(destination);
        const auto path_headings = spinning || at_goal
                                     ? std::vector<double>{}
                                     : pathNormalHeadings(route);
        Vec3d world = Vec3d::Zero();
        if (interval && !at_goal) {
          world = route.waypoints[interval->index].linear_velocity;
        }
        if (interval && spinning) {
          // 两个通道均已有明确指令，无需再通过位置环重求平移。
          out.yaw_rate_rps = spin_rate;
        } else if (c_.mpc_enabled) {
          // Sample by trajectory time relative to now, not by waypoint density.
          // Spin holds the issued yaw rate over the prediction window. Normal
          // yaw is unwrapped relative to the measured heading.
          std::vector<mpc::Reference> reference;
          const double elapsed = (in.now_ns - route.header.stamp_ns) * 1e-9;
          double previous_yaw = heading;
          std::size_t index = 0;
          for (int k = 0; k < c_.mpc_options.horizon; ++k) {
            const double t = elapsed + (k + 1) * c_.mpc_options.step_s;
            while (index + 1 < route.waypoints.size()
                   && route.waypoints[index + 1].time_from_start_s < t) {
              ++index;
            }
            const auto& a = route.waypoints[index];
            const auto& b = route.waypoints[std::min(
                index + 1, route.waypoints.size() - 1)];
            const double duration = b.time_from_start_s - a.time_from_start_s;
            const double ratio =
                duration > 0
                    ? std::clamp((t - a.time_from_start_s) / duration, 0., 1.)
                    : 0.;
            const Vec3d position =
                at_goal ? pose.position
                        : Vec3d(a.pose.position
                                + ratio * (b.pose.position - a.pose.position));
            mpc::Reference r;
            if (!interval && !at_goal
                && t < route.waypoints.back().time_from_start_s) {
              r.velocity = a.linear_velocity
                         + ratio * (b.linear_velocity - a.linear_velocity);
            }
            if (spinning) {
              previous_yaw += spin_rate * c_.mpc_options.step_s;
              r.velocity.z() = spin_rate;
            } else {
              double angle = goal_heading;
              if (!at_goal && (goal - position).head<2>().norm() > tolerance) {
                const double start_heading = path_headings[index];
                const double end_heading = path_headings[std::min(
                    index + 1, path_headings.size() - 1)];
                angle = start_heading
                      + ratio
                            * std::remainder(end_heading - start_heading,
                                             2 * kPi);
              }
              const double turn = std::remainder(angle - previous_yaw, 2 * kPi);
              if (k > 0) {
                r.velocity.z() = turn / c_.mpc_options.step_s;
              }
              previous_yaw += turn;
            }
            // 全向模型的航向与 XY 解耦。已有平移指令时只使用航向解，
            // 令 XY 保持当前位置，实际速度在下方独立做扫掠检查。
            const auto& xy = interval ? pose.position : position;
            r.pose = {xy.x(), xy.y(), previous_yaw};
            reference.push_back(r);
          }
          const auto solution = solver_.solve(
              {pose.position.x(), pose.position.y(), heading}, reference,
              in.robot.max_speed_mps, in.robot.max_yaw_rate_rps,
              spinning ? std::optional<double>{spin_rate} : std::nullopt);
          if (!solution.valid) {
            return invalid();
          }
          Vec3d previous = pose.position;
          // Check the entire optimized rollout, including the circumscribed
          // robot footprint. A feasible QP is not evidence of collision-free
          // terrain.
          if (!interval && !at_goal) {
            for (const auto& x : solution.predicted) {
              const Vec3d next(x.x(), x.y(), pose.position.z());
              if (!guard.segment(previous, next)) {
                return invalid();
              }
              previous = next;
            }
            world = {solution.velocity.x(), solution.velocity.y(), 0};
          }
          out.yaw_rate_rps = spinning
                               ? spin_rate
                               : limitedYawRate(in, solution.velocity.z());
        } else {
          if (!interval && !at_goal) {
            world.head<2>() = pid_.linear(delta.head<2>(), distance,
                                          in.robot.max_speed_mps, in.dt_s);
          }
          if (spinning) {
            out.yaw_rate_rps = spin_rate;
          } else {
            const double angle = at_goal ? goal_heading
                                         : path_headings[nearest];
            out.yaw_rate_rps = limitedYawRate(
                in, pid_.yawRate(angle, heading, in.dt_s));
          }
        }
        out.linear_velocity = {
            std::cos(heading) * world.x() + std::sin(heading) * world.y(),
            -std::sin(heading) * world.x() + std::cos(heading) * world.y(), 0};
        // Sweep at least the command lifetime and the measured control
        // interval.
        const double horizon = std::max({in.dt_s, c_.validity * 1e-9, .3});
        if (!out.linear_velocity.allFinite() || !std::isfinite(out.yaw_rate_rps)
            || !guard.segment(pose.position, pose.position + world * horizon)) {
          out.linear_velocity.setZero();
          out.yaw_rate_rps = 0;
          return invalid();
        }
        previous_yaw_rate_ = out.yaw_rate_rps;
        out.status = DataStatus::kValid;
        return out;
      }

    private:
      /// @brief 先应用车体限速，再限制正常控制周期之间的角速度变化。
      double limitedYawRate(const ControlInput& in, double target) const {
        const double max_rate = in.robot.max_yaw_rate_rps;
        const double previous = std::clamp(previous_yaw_rate_, -max_rate,
                                           max_rate);
        const double step = kYawAccelerationRps2 * in.dt_s;
        return std::clamp(std::clamp(target, -max_rate, max_rate),
                          previous - step, previous + step);
      }

      void reset() {
        solver_.reset();
        pid_.reset();
        previous_yaw_rate_ = 0;
      }
      Config c_;
      mpc::Solver solver_;
      pid::Tracking pid_;
      bool initialized_{false};
      ChassisMotionMode motion_mode_{ChassisMotionMode::kPathNormal};
      TranslationMode translation_mode_{TranslationMode::kTrackTrajectory};
      double previous_yaw_rate_{0};
      std::optional<Timestamp> last_now_, recovery_started_;
      Vec3d recovery_origin_{Vec3d::Zero()};
      std::optional<std::uint64_t> task_;
    };
  }  // namespace
  std::filesystem::path defaultConfigPath(const std::string& algorithm) {
    if (algorithm != "omni_pid" && algorithm != "mpc") {
      throw std::invalid_argument("unknown controller algorithm: " + algorithm);
    }
    return common::config::moduleFile(
        std::filesystem::path(PURE_NAV_CONTROLLER_ROOT) / algorithm);
  }
  std::unique_ptr<core::INavigationFactory> makeFactoryFor(
      const std::string& algorithm) {
    const auto path = defaultConfigPath(algorithm);
    const auto root = common::config::load(path);
    if (common::config::value<std::string>(root, "algorithm") != algorithm) {
      throw std::invalid_argument(
          "controller config belongs to another algorithm: " + path.string());
    }
    return makeFactory(path);
  }
  std::unique_ptr<core::INavigationFactory> makeFactory(
      const std::filesystem::path& path) {
    using namespace common::config;
    try {
      const auto root = common::config::load(path);
      const auto algorithm = value<std::string>(root, "algorithm");
      if (algorithm == "mpc") {
        keys(
            root,
            {"version", "algorithm", "frequency_hz", "validity_s",
             "max_cell_age_s", "lookahead_m", "position_tolerance_m", "horizon",
             "iterations", "step_s", "position_weight", "heading_weight",
             "velocity_weight", "slew_weight", "terminal_weight", "tolerance"},
            "mpc controller");
        if (value<int>(root, "version") != 1) {
          throw std::invalid_argument("unsupported MPC version");
        }
        const double validity = number(root, "validity_s"),
                     age = number(root, "max_cell_age_s");
        if (validity < 1e-9 || validity > 1 || age < 1e-9 || age > 3600) {
          throw std::invalid_argument("controller duration out of range");
        }
        Config config{};
        config.frequency = number(root, "frequency_hz");
        if (config.frequency > 10000) {
          throw std::invalid_argument("MPC frequency exceeds 10000 Hz");
        }
        config.lookahead = number(root, "lookahead_m");
        config.tolerance = number(root, "position_tolerance_m");
        config.validity = static_cast<Timestamp>(validity * 1e9);
        config.cell_age = static_cast<Timestamp>(age * 1e9);
        config.mpc_enabled = true;
        auto& o = config.mpc_options;
        o.horizon = value<int>(root, "horizon");
        o.iterations = value<int>(root, "iterations");
        o.step_s = number(root, "step_s");
        o.position_weight = number(root, "position_weight");
        o.heading_weight = number(root, "heading_weight");
        o.velocity_weight = number(root, "velocity_weight");
        o.slew_weight = number(root, "slew_weight");
        o.terminal_weight = number(root, "terminal_weight");
        o.tolerance = number(root, "tolerance");
        const mpc::Solver validate(o);
        return std::make_unique<NavigationFactory<Controller>>(
            [config] { return std::make_unique<Controller>(config); });
      }
      keys(root,
           {"version", "algorithm", "frequency_hz", "validity_s",
            "max_cell_age_s", "lookahead_m", "position_tolerance_m",
            "translation_kp", "translation_ki", "translation_kd", "rotation_kp",
            "rotation_ki", "rotation_kd"},
           "controller");
      if (value<int>(root, "version") != 1
          || value<std::string>(root, "algorithm") != "omni_pid") {
        throw std::invalid_argument(
            "unsupported controller version or algorithm");
      }
      const double validity = number(root, "validity_s"),
                   age = number(root, "max_cell_age_s");
      if (validity < 1e-9 || validity > 1 || age < 1e-9 || age > 3600) {
        throw std::invalid_argument("controller duration out of range");
      }
      const Config config{number(root, "frequency_hz"),
                          number(root, "lookahead_m"),
                          number(root, "position_tolerance_m"),
                          number(root, "translation_kp", true),
                          number(root, "translation_ki", true),
                          number(root, "translation_kd", true),
                          number(root, "rotation_kp", true),
                          number(root, "rotation_ki", true),
                          number(root, "rotation_kd", true),
                          static_cast<Timestamp>(validity * 1e9),
                          static_cast<Timestamp>(age * 1e9)};
      return std::make_unique<NavigationFactory<Controller>>(
          [config] { return std::make_unique<Controller>(config); });
    } catch (const YAML::Exception& e) {
      throw std::invalid_argument(path.string() + ": " + e.what());
    }
  }
}  // namespace pure::controller
