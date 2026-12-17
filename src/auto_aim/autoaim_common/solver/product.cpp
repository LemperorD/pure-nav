#include "autoaim_common/solver/product.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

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

  core::TargetPredictionRequest GimbalSolver::predictionRequest(
      core::Timestamp now_ns) const {
    if (!options_.ballistic) {
      return {now_ns, 10000000, 1};
    }
    constexpr core::Timestamp step_ns = 10000000;
    const double span = options_.projectile.launch_latency_s
                      + options_.projectile.max_flight_time_s;
    const auto span_ns = static_cast<core::Timestamp>(
        std::ceil(span * 1e9 - 1e-6));
    const std::size_t count = std::clamp<std::size_t>(
        1 + static_cast<std::size_t>((span_ns + step_ns - 1) / step_ns), 1,
        201);
    return {now_ns, step_ns, count};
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
    if (options_.ballistic) {
      const core::Vec3d muzzle(options_.muzzle_offset_m[0],
                               options_.muzzle_offset_m[1],
                               options_.muzzle_offset_m[2]);
      const core::Vec3d launch_offset = offset + muzzle;
      const auto inverse = base_pose.orientation.inverse();
      std::vector<gimbal::BallisticSample> samples;
      samples.reserve(target.points.size());
      for (const auto& point : target.points) {
        if (point.stamp_ns < now_ns || point.stamp_ns > target.valid_until_ns) {
          continue;
        }
        if (!point.pose.position.allFinite()) {
          samples.clear();
          break;
        }
        samples.push_back({(point.stamp_ns - now_ns) * 1e-9,
                           inverse * (point.pose.position - base_pose.position)
                               - launch_offset});
      }
      const core::Vec3d gravity_base =
          inverse * core::Vec3d(0., 0., -options_.projectile.gravity_mps2);
      const auto ballistic = gimbal::solve(samples, gravity_base,
                                           options_.projectile);
      if (ballistic.valid) {
        solution.yaw_rad = ballistic.yaw_rad;
        solution.pitch_rad = ballistic.pitch_rad;
        solution.flight_time_s = ballistic.flight_time_s;
        const auto& feedback = observer.gimbal;
        const double target_age =
            static_cast<double>(now_ns - target.header.stamp_ns) * 1e-9;
        const double feedback_age =
            static_cast<double>(now_ns - feedback.header.stamp_ns) * 1e-9;
        const bool feedback_valid = feedback.status == core::DataStatus::kValid
                                 && feedback.header.frame == core::Frame::kBase
                                 && feedback.header.stamp_ns <= now_ns
                                 && std::isfinite(feedback_age)
                                 && feedback_age <= options_.max_feedback_age_s
                                 && std::isfinite(feedback.yaw)
                                 && std::isfinite(feedback.pitch)
                                 && std::isfinite(feedback.yaw_rate_rps)
                                 && std::isfinite(feedback.pitch_rate_rps);
        const bool target_valid = std::isfinite(target_age)
                               && target_age <= options_.max_target_age_s;
        const double yaw_now = feedback.yaw
                             + feedback.yaw_rate_rps * feedback_age;
        const double pitch_now = feedback.pitch
                               + feedback.pitch_rate_rps * feedback_age;
        const double yaw_error = std::remainder(solution.yaw_rad - yaw_now,
                                                2. * std::acos(-1.));
        const double pitch_error = solution.pitch_rad - pitch_now;
        const double required_s = options_.projectile.launch_latency_s
                                + ballistic.flight_time_s;
        const double remaining_s =
            static_cast<double>(target.valid_until_ns - now_ns) * 1e-9;
        solution.fire_authorized =
            feedback_valid && target_valid && required_s <= remaining_s
            && !target.lidar_assisted
            && std::abs(yaw_error) <= options_.fire_tolerance_rad
            && std::abs(pitch_error) <= options_.fire_tolerance_rad;
      }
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
