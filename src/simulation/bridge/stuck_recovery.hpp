#pragma once

#include <optional>

#include "data/nav_ds.hpp"

namespace pure::simulation {
  enum class RecoveryPhase {
    kTracking,
    kChecking,
    kBackingOff,
    kReplanning,
    kBlocked
  };

  const char* recoveryPhaseName(RecoveryPhase phase) noexcept;

  struct RecoveryUpdate {
    RecoveryPhase phase{RecoveryPhase::kTracking};
    core::Trajectory trajectory;  ///< 仅退出直线通过复核时有效。
    core::RobotCapability robot;  ///< 控制器复核退出直线时使用同一膨胀包络。
  };

  /// @brief 检测卡滞、生成限速退出轨迹并请求重新规划。单仿真线程使用。
  class StuckRecovery {
  public:
    RecoveryUpdate update(
        core::Timestamp now, const core::NavigationState& state,
        const core::NavigationGoal& goal, const core::TerrainMap& terrain,
        const core::RobotCapability& robot, double previous_tracking_speed_mps);

  private:
    struct PositionSample {
      core::Timestamp time{0};
      core::Vec3d position{core::Vec3d::Zero()};
    };

    RecoveryPhase phase_{RecoveryPhase::kTracking};
    std::optional<core::DataHeader> last_state_;
    std::uint64_t task_id_{0};
    PositionSample attempt_, progress_;
  };
}  // namespace pure::simulation
