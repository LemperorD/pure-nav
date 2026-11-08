#pragma once

#include "core/navigation_factory.hpp"
#include "pb_omni_pid_pursuit_controller/core/pid.hpp"

namespace pure_nav {
struct PidControllerConfig {
  double translation_kp{2.0}, translation_ki{0.0}, translation_kd{0.2};
  double rotation_kp{2.0}, rotation_ki{0.0}, rotation_kd{0.2};
  double integral_limit{0.5};
  double lookahead_distance{0.3};
  double max_linear_speed{1.0};  // 平移向量模长，m/s
  double max_angular_speed{1.5}; // rad/s
  double position_tolerance{0.05};
  double yaw_tolerance{0.05};
};

// 全向底盘位置 PID。D 项采用实测速度阻尼，避免前视点切换产生微分冲击。
// 更换任务/路径方向时调用 reset()；普通同一路径的逐帧更新不需要 reset()。
class PidController final : public IController {
 public:
  explicit PidController(PidControllerConfig config = {});
  void reset() override;
  [[nodiscard]] std::optional<Velocity> control(
      const Path& path, Pose pose, Velocity measured, double dt) override;

 private:
  PidControllerConfig config_;
  pb_omni_pid_pursuit_controller::PID x_pid_, y_pid_, yaw_pid_;
};

class PidControlFactory final : public IControlFactory {
 public:
  explicit PidControlFactory(PidControllerConfig config = {});
  [[nodiscard]] std::unique_ptr<IController> createController() const override;

 private:
  PidControllerConfig config_;
};
} // namespace pure_nav
