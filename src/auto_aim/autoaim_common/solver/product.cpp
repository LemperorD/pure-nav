#include "autoaim_common/solver/product.hpp"

#include <algorithm>

#include "gimbal/gimbal_solver.hpp"

namespace pure::autoaim::detail {

  GimbalSolver::GimbalSolver(Options options) : options_(options) {
  }

  void GimbalSolver::init() {
    // 几何解算无跨帧状态。
  }

  double GimbalSolver::getFreq() const noexcept {
    return options_.frequency_hz;
  }

  core::AimSolution GimbalSolver::solve(const core::TargetState& target,
                                        const core::ObserverState& observer,
                                        core::Timestamp now_ns) {
    core::AimSolution solution;
    solution.header.stamp_ns = now_ns;
    solution.header.frame = core::Frame::kBase;
    solution.track_id = target.track_id;
    solution.status = core::DataStatus::kInvalid;

    // 目标已丢失、观测者无效或超出有效期限时不输出角度。
    if (target.tracking == core::TrackingState::kLost
        || target.tracking == core::TrackingState::kAcquiring
        || observer.status != core::DataStatus::kValid
        || target.valid_until_ns < now_ns
        || target.header.frame != observer.header.frame) {
      return solution;
    }

    // 参考系 -> base：目标位置先经车体位姿逆变换，再扣除云台安装平移。
    const auto& base_pose = observer.base_pose;
    const core::Vec3d in_base = base_pose.orientation.inverse()
                              * (target.pose.position - base_pose.position);
    const core::Vec3d offset(options_.gimbal_offset_m[0],
                             options_.gimbal_offset_m[1],
                             options_.gimbal_offset_m[2]);
    const core::Vec3d delta = in_base - offset;

    if (!gimbal::solve(delta, solution.yaw_rad, solution.pitch_rad)) {
      return solution;
    }
    solution.valid_until_ns = std::min(
        target.valid_until_ns,
        now_ns + static_cast<core::Timestamp>(options_.validity_s * 1e9));
    solution.status = core::DataStatus::kValid;
    return solution;
  }

}  // namespace pure::autoaim::detail
