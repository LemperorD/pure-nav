#include <cmath>
#include <memory>
#include <stdexcept>

#include "autoaim_common/factory_detail.hpp"
#include "autoaim_common/solver.hpp"
#include "autoaim_common/solver/controller_product.hpp"
#include "autoaim_common/solver/product.hpp"
#include "config/yaml.hpp"

namespace pure::autoaim {
  namespace cfg = common::config;
  namespace {
    gimbal::MpcOptions readMpc(const YAML::Node& node, double frequency_hz) {
      cfg::keys(node,
                {"horizon", "iterations", "step_s", "response_time_s",
                 "angle_weight", "rate_weight", "effort_weight", "slew_weight",
                 "terminal_weight", "tolerance"},
                "solver.mpc");
      gimbal::MpcOptions m;
      m.horizon = cfg::value<int>(node, "horizon");
      m.iterations = cfg::value<int>(node, "iterations");
      m.step_s = cfg::number(node, "step_s");
      m.response_time_s = cfg::number(node, "response_time_s");
      m.angle_weight = cfg::number(node, "angle_weight");
      m.rate_weight = cfg::number(node, "rate_weight");
      m.effort_weight = cfg::number(node, "effort_weight");
      m.slew_weight = cfg::number(node, "slew_weight", true);
      m.terminal_weight = cfg::number(node, "terminal_weight");
      m.tolerance = cfg::number(node, "tolerance");
      if (m.step_s > 0.1 || m.response_time_s > 1 || m.step_s * m.horizon > 2
          || std::abs(m.step_s * frequency_hz - 1) > 1e-6) {
        throw std::invalid_argument(
            "MPC step must match frequency and horizon <= 2 s");
      }
      (void)gimbal::MpcController(m);
      return m;
    }

    std::array<gimbal::PidOptions, 2> readPid(const YAML::Node& node) {
      std::array<gimbal::PidOptions, 2> result;
      cfg::keys(node, {"yaw", "pitch"}, "solver.pid");
      int axis = 0;
      for (const auto name : {"yaw", "pitch"}) {
        const auto gains = node[name];
        cfg::keys(gains, {"kp", "ki", "kd", "integral_limit_rps"},
                  std::string("solver.pid.") + name);
        auto& p = result[axis++];
        p.kp = cfg::number(gains, "kp", true);
        p.ki = cfg::number(gains, "ki", true);
        p.kd = cfg::number(gains, "kd", true);
        p.integral_limit_rps = cfg::number(gains, "integral_limit_rps", true);
        if (p.kp > 1000 || p.ki > 1000 || p.kd > 100
            || p.integral_limit_rps > 100) {
          throw std::invalid_argument("PID gains or integral limit too large");
        }
      }
      return result;
    }
  }  // namespace

  std::filesystem::path defaultSolverConfigPath(const std::string& algorithm) {
    if (algorithm != "gimbal" && algorithm != "gimbal_pid"
        && algorithm != "gimbal_mpc" && algorithm != "gimbal_ballistic") {
      throw std::invalid_argument("unknown solver algorithm: " + algorithm);
    }
    return cfg::moduleFile(std::filesystem::path(PURE_NAV_AUTOAIM_ROOT)
                           / "solver" / "backends" / algorithm);
  }

  std::unique_ptr<core::IAutoAimFactory> makeSolverFactoryFor(
      const std::string& algorithm) {
    const auto path = defaultSolverConfigPath(algorithm);
    const auto root = cfg::load(path);
    if (cfg::value<std::string>(root, "algorithm") != algorithm) {
      throw std::invalid_argument("solver config belongs to another algorithm: "
                                  + path.string());
    }
    return makeSolverFactory(path);
  }

  std::unique_ptr<core::IAutoAimFactory> makeSolverFactory(
      const std::filesystem::path& path) {
    try {
      const auto root = cfg::load(path);
      cfg::keys(root,
                {"version", "algorithm", "frequency_hz", "gimbal_offset_m",
                 "validity_s", "control", "pid", "mpc", "ballistics"},
                "solver");
      const auto algorithm = cfg::value<std::string>(root, "algorithm");
      if (cfg::value<int>(root, "version") != 1
          || (algorithm != "gimbal" && algorithm != "gimbal_pid"
              && algorithm != "gimbal_mpc"
              && algorithm != "gimbal_ballistic")) {
        throw std::invalid_argument("unsupported solver version or algorithm");
      }
      detail::GimbalSolver::Options options;
      options.frequency_hz = cfg::number(root, "frequency_hz");
      detail::checkFrequency(options.frequency_hz, "solver");
      options.gimbal_offset_m = detail::readVector3(root, "gimbal_offset_m");
      options.validity_s = cfg::number(root, "validity_s");
      if (options.validity_s > 1) {
        throw std::invalid_argument("validity_s exceeds 1 s");
      }
      if (algorithm == "gimbal_ballistic") {
        if (!root["ballistics"]) {
          throw std::invalid_argument(
              "gimbal_ballistic requires a ballistics block");
        }
        const auto ballistics = root["ballistics"];
        cfg::keys(ballistics,
                  {"initial_speed_mps", "gravity_mps2", "launch_latency_s",
                   "muzzle_offset_m", "max_flight_time_s", "fire_tolerance_rad",
                   "max_target_age_s", "max_feedback_age_s"},
                  "solver.ballistics");
        options.ballistic = true;
        options.projectile.initial_speed_mps = cfg::number(ballistics,
                                                           "initial_speed_mps");
        options.projectile.gravity_mps2 = cfg::number(ballistics,
                                                      "gravity_mps2");
        options.projectile.launch_latency_s = cfg::number(
            ballistics, "launch_latency_s", true);
        options.projectile.max_flight_time_s = cfg::number(ballistics,
                                                           "max_flight_time_s");
        options.muzzle_offset_m = detail::readVector3(ballistics,
                                                      "muzzle_offset_m");
        options.fire_tolerance_rad = cfg::number(ballistics,
                                                 "fire_tolerance_rad");
        options.max_target_age_s = cfg::number(ballistics, "max_target_age_s");
        options.max_feedback_age_s = cfg::number(ballistics,
                                                 "max_feedback_age_s");
        if (options.projectile.initial_speed_mps > 200
            || options.projectile.gravity_mps2 > 50
            || options.projectile.launch_latency_s > 1
            || options.projectile.max_flight_time_s > 2
            || options.projectile.launch_latency_s
                       + options.projectile.max_flight_time_s
                   > 2.
            || options.fire_tolerance_rad > .5 || options.max_target_age_s > 2
            || options.max_feedback_age_s > 1) {
          throw std::invalid_argument("ballistics parameter out of range");
        }
      } else if (root["ballistics"]) {
        throw std::invalid_argument(
            "ballistics parameters belong only to gimbal_ballistic");
      }
      if (algorithm == "gimbal_pid" || algorithm == "gimbal_mpc") {
        detail::GimbalController::Options control;
        control.geometry = options;
        control.use_mpc = algorithm == "gimbal_mpc";
        const auto limits = root["control"];
        cfg::keys(limits,
                  {"max_yaw_rate_rps", "max_pitch_rate_rps",
                   "max_feedback_age_s", "reset_interval_s"},
                  "solver.control");
        control.max_rate_rps = {cfg::number(limits, "max_yaw_rate_rps"),
                                cfg::number(limits, "max_pitch_rate_rps")};
        control.max_feedback_age_s = cfg::number(limits, "max_feedback_age_s");
        control.reset_interval_s = cfg::number(limits, "reset_interval_s");
        if (control.max_rate_rps[0] > 100 || control.max_rate_rps[1] > 100
            || control.max_feedback_age_s > 1 || control.reset_interval_s > 1
            || control.reset_interval_s < 1 / options.frequency_hz) {
          throw std::invalid_argument(
              "invalid gimbal control limits or timing");
        }
        if (control.use_mpc) {
          if (root["pid"]) {
            throw std::invalid_argument(
                "PID parameters do not belong to gimbal_mpc");
          }
          control.mpc = readMpc(root["mpc"], options.frequency_hz);
        } else {
          if (root["mpc"]) {
            throw std::invalid_argument(
                "MPC parameters do not belong to gimbal_pid");
          }
          control.pid = readPid(root["pid"]);
        }
        return std::make_unique<core::AutoAimFactory<detail::GimbalController>>(
            [control] {
              return std::make_unique<detail::GimbalController>(control);
            });
      }
      if (root["control"] || root["pid"] || root["mpc"]) {
        throw std::invalid_argument(
            "geometric gimbal does not use controller parameters");
      }
      return std::make_unique<core::AutoAimFactory<detail::GimbalSolver>>(
          [options] {
            return std::make_unique<detail::GimbalSolver>(options);
          });
    } catch (const YAML::Exception& error) {
      throw std::invalid_argument(path.string() + ": " + error.what());
    }
  }

}  // namespace pure::autoaim
