#include "autoaim_common/solver/product.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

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

  core::AimSolution GimbalSolver::solve(const core::TargetPrediction& target,
                                        const core::ObserverState& observer,
                                        core::Timestamp now_ns) {
    core::AimSolution solution;
    solution.header.stamp_ns = now_ns;
    solution.header.frame = core::Frame::kBase;
    solution.track_id = target.track_id;
    solution.status = core::DataStatus::kInvalid;

    // 目标已丢失、观测者无效或超出有效期限时不输出角度。
    if (now_ns < 0 || target.points.empty()
        || target.points.front().stamp_ns != now_ns
        || target.tracking == core::TrackingState::kLost
        || target.tracking == core::TrackingState::kAcquiring
        || observer.status != core::DataStatus::kValid
        || target.valid_until_ns <= now_ns || target.header.stamp_ns < 0
        || target.header.stamp_ns > now_ns
        || target.header.frame == core::Frame::kUnknown
        || target.header.frame != observer.header.frame
        || !target.points.front().pose.position.allFinite()
        || !observer.base_pose.position.allFinite()
        || !observer.base_pose.orientation.coeffs().allFinite()
        || std::abs(observer.base_pose.orientation.norm() - 1) > 1e-6) {
      return solution;
    }

    // 参考系 -> base：目标位置先经车体位姿逆变换，再扣除云台安装平移。
    const auto& base_pose = observer.base_pose;
    const core::Vec3d in_base = base_pose.orientation.inverse()
                              * (target.points.front().pose.position
                                 - base_pose.position);
    const core::Vec3d offset(options_.gimbal_offset_m[0],
                             options_.gimbal_offset_m[1],
                             options_.gimbal_offset_m[2]);
    const core::Vec3d delta = in_base - offset;

    if (!gimbal::solve(delta, solution.yaw_rad, solution.pitch_rad)) {
      return solution;
    }
    const auto validity = static_cast<core::Timestamp>(options_.validity_s
                                                       * 1e9);
    if (now_ns > std::numeric_limits<core::Timestamp>::max() - validity) {
      return solution;
    }
    solution.valid_until_ns = std::min(target.valid_until_ns,
                                       now_ns + validity);
    solution.status = core::DataStatus::kValid;
    return solution;
  }

}  // namespace pure::autoaim::detail
