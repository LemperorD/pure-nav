#include "pure_nav/pid_controller.hpp"

#include <limits>

namespace pure_nav {
namespace {
PidControllerConfig validate(PidControllerConfig c) {
  for (double v : {c.translation_kp, c.translation_ki, c.translation_kd,
                   c.rotation_kp, c.rotation_ki, c.rotation_kd, c.integral_limit}) {
    if (!std::isfinite(v) || v < 0)
      throw std::invalid_argument("PID gains and integral limit must be finite and nonnegative");
  }
  for (double v : {c.lookahead_distance, c.max_linear_speed, c.max_angular_speed,
                   c.position_tolerance, c.yaw_tolerance}) {
    if (!std::isfinite(v) || v <= 0)
      throw std::invalid_argument("PID distances, tolerances and speed limits must be finite and positive");
  }
  return c;
}

// 先投影到最近路径线段，再沿路径弧长向前寻找目标；支持稀疏点和重复点。
Pose lookahead(const Path& path, Pose pose, double remaining) {
  Pose nearest = path.front();
  std::size_t next = 1;
  double best = distance(pose, nearest);
  for (std::size_t i = 1; i < path.size(); ++i) {
    const Pose a = path[i - 1], b = path[i];
    const double length = distance(a, b);
    if (length == 0) continue;
    const double ux = (b.x - a.x) / length, uy = (b.y - a.y) / length;
    const double along = std::clamp((pose.x - a.x) * ux + (pose.y - a.y) * uy, 0.0, length);
    const double t = along / length;
    Pose projected{a.x + along * ux, a.y + along * uy,
                   wrap(a.yaw + t * wrap(b.yaw - a.yaw))};
    const double d = distance(pose, projected);
    if (d < best) {
      best = d;
      nearest = projected;
      next = i;
    }
  }
  for (std::size_t i = next; i < path.size(); ++i) {
    const double length = distance(nearest, path[i]);
    if (length > remaining) {
      const double t = remaining / length;
      return {nearest.x + t * (path[i].x - nearest.x),
              nearest.y + t * (path[i].y - nearest.y),
              wrap(nearest.yaw + t * wrap(path[i].yaw - nearest.yaw))};
    }
    remaining -= length;
    nearest = path[i];
  }
  return path.back();
}
} // namespace

PidController::PidController(PidControllerConfig config)
    : config_(validate(config)),
      x_pid_(1, std::numeric_limits<double>::max(), -std::numeric_limits<double>::max(),
             config_.translation_kp, 0, config_.translation_ki, config_.integral_limit),
      y_pid_(1, std::numeric_limits<double>::max(), -std::numeric_limits<double>::max(),
             config_.translation_kp, 0, config_.translation_ki, config_.integral_limit),
      yaw_pid_(1, std::numeric_limits<double>::max(), -std::numeric_limits<double>::max(),
               config_.rotation_kp, 0, config_.rotation_ki, config_.integral_limit) {}

void PidController::reset() {
  x_pid_.reset();
  y_pid_.reset();
  yaw_pid_.reset();
}

std::optional<Velocity> PidController::control(const Path& path, Pose pose,
                                              Velocity measured, double dt) {
  const auto fail = [this]() -> std::optional<Velocity> { reset(); return std::nullopt; };
  if (path.empty() || !finite(pose) || !std::isfinite(measured.x) ||
      !std::isfinite(measured.y) || !std::isfinite(measured.yaw) ||
      !std::isfinite(dt) || dt <= 0) return fail();
  for (const auto& point : path) {
    if (!finite(point) || !std::isfinite(distance(pose, point))) return fail();
  }
  const bool at_position = distance(pose, path.back()) <= config_.position_tolerance;
  if (at_position && std::abs(wrap(path.back().yaw - pose.yaw)) <= config_.yaw_tolerance) {
    reset();
    return Velocity{};
  }
  const Pose target = at_position ? path.back() : lookahead(path, pose, config_.lookahead_distance);
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  double vx = 0, vy = 0;
  if (at_position) {
    x_pid_.reset();
    y_pid_.reset();
  } else {
    vx = x_pid_.calculate(target.x - pose.x, 0, dt) -
         config_.translation_kd * (c * measured.x - s * measured.y);
    vy = y_pid_.calculate(target.y - pose.y, 0, dt) -
         config_.translation_kd * (s * measured.x + c * measured.y);
  }
  double omega = yaw_pid_.calculate(wrap(target.yaw - pose.yaw), 0, dt) -
                 config_.rotation_kd * measured.yaw;
  const double speed = std::hypot(vx, vy);
  if (!std::isfinite(speed) || !std::isfinite(omega)) return fail();
  if (speed > config_.max_linear_speed) {
    vx *= config_.max_linear_speed / speed;
    vy *= config_.max_linear_speed / speed;
  }
  omega = std::clamp(omega, -config_.max_angular_speed, config_.max_angular_speed);
  return Velocity{c * vx + s * vy, -s * vx + c * vy, omega};
}

PidControlFactory::PidControlFactory(PidControllerConfig config) : config_(validate(config)) {}

std::unique_ptr<IController> PidControlFactory::createController() const {
  return std::make_unique<PidController>(config_);
}
} // namespace pure_nav
