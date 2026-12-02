#include "autoaim_common/solver/controller_product.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "gimbal/gimbal_solver.hpp"

namespace pure::autoaim::detail {
  namespace {
    constexpr double kPi = 3.14159265358979323846;

    double seconds(core::Timestamp later, core::Timestamp earlier) {
      return (static_cast<double>(later) - static_cast<double>(earlier)) * 1e-9;
    }

    bool reference(const core::Vec3d& position, const core::Vec3d& velocity,
                   std::array<gimbal::AxisReference, 2>& result) {
      if (!position.allFinite() || !velocity.allFinite()
          || !gimbal::solve(position, result[0].angle_rad,
                            result[1].angle_rad)) {
        return false;
      }
      const double horizontal_sq = position.head<2>().squaredNorm();
      const double horizontal = std::sqrt(horizontal_sq);
      result[0].rate_rps = (position.x() * velocity.y()
                            - position.y() * velocity.x())
                         / horizontal_sq;
      const double horizontal_rate = position.head<2>().dot(velocity.head<2>())
                                   / horizontal;
      result[1].rate_rps = (horizontal * velocity.z()
                            - position.z() * horizontal_rate)
                         / position.squaredNorm();
      return std::isfinite(result[0].rate_rps)
          && std::isfinite(result[1].rate_rps);
    }

    bool validInput(const core::TargetPrediction& target,
                    const core::ObserverState& observer, core::Timestamp now_ns,
                    double max_age_s) {
      const auto fresh = [&](core::Timestamp stamp) {
        return stamp >= 0 && stamp <= now_ns
            && seconds(now_ns, stamp) <= max_age_s;
      };
      const auto& feedback = observer.gimbal;
      const auto& base = observer.base_pose;
      if (now_ns < 0 || target.points.empty()
          || target.points.front().stamp_ns != now_ns
          || (target.tracking != core::TrackingState::kTracking
              && target.tracking != core::TrackingState::kPredicting)
          || target.valid_until_ns <= now_ns
          || observer.status != core::DataStatus::kValid
          || feedback.status != core::DataStatus::kValid
          || target.header.frame == core::Frame::kUnknown
          || target.header.frame != observer.header.frame
          || feedback.header.frame != core::Frame::kBase
          || feedback.header.stamp_ns != observer.header.stamp_ns
          || !fresh(target.header.stamp_ns) || !fresh(observer.header.stamp_ns)
          || !base.position.allFinite()
          || !base.orientation.coeffs().allFinite()
          || std::abs(base.orientation.norm() - 1) > 1e-6
          || !std::isfinite(feedback.yaw) || !std::isfinite(feedback.pitch)
          || !std::isfinite(feedback.yaw_rate_rps)
          || !std::isfinite(feedback.pitch_rate_rps)) {
        return false;
      }
      return true;
    }

    bool pointReference(const core::TargetPredictionPoint& point,
                        const core::Pose3D& base, const core::Vec3d& offset,
                        std::array<gimbal::AxisReference, 2>& result) {
      if (!point.pose.orientation.coeffs().allFinite()
          || std::abs(point.pose.orientation.norm() - 1) > 1e-6) {
        return false;
      }
      const auto inverse = base.orientation.conjugate();
      return reference(inverse * (point.pose.position - base.position) - offset,
                       inverse * point.velocity, result);
    }

    bool predictiveReferences(
        const core::TargetPrediction& target, const core::Pose3D& base,
        const core::Vec3d& offset, const std::array<double, 2>& angle,
        const std::array<gimbal::AxisReference, 2>& current,
        const core::TargetPredictionRequest& request,
        std::array<std::vector<gimbal::AxisReference>, 2>& references) {
      const auto span = static_cast<core::Timestamp>(request.count - 1)
                      * request.step_ns;
      if (target.points.size() < request.count
          || request.start_ns
                 > std::numeric_limits<core::Timestamp>::max() - span) {
        return false;
      }
      for (auto& axis : references) {
        axis.reserve(request.count - 1);
      }
      double previous_yaw =
          angle[0] + std::remainder(current[0].angle_rad - angle[0], 2 * kPi);
      for (std::size_t k = 1; k < request.count; ++k) {
        const auto& point = target.points[k];
        std::array<gimbal::AxisReference, 2> predicted;
        if (point.stamp_ns
                != request.start_ns
                       + static_cast<core::Timestamp>(k) * request.step_ns
            || point.stamp_ns > target.valid_until_ns
            || !pointReference(point, base, offset, predicted)) {
          return false;
        }
        // 只变换预测器给出的状态；按相邻点展开 yaw，禁止在控制层补造运动序列。
        previous_yaw += std::remainder(predicted[0].angle_rad - previous_yaw,
                                       2 * kPi);
        predicted[0].angle_rad = previous_yaw - angle[0];
        predicted[1].angle_rad -= angle[1];
        for (int axis = 0; axis < 2; ++axis) {
          references[axis].push_back(predicted[axis]);
        }
      }
      return true;
    }
  }  // namespace

  GimbalController::GimbalController(Options options)
      : options_(options),
        pid_{gimbal::PidController(options.pid[0]),
             gimbal::PidController(options.pid[1])} {
    if (options_.use_mpc) {
      for (auto& axis : mpc_) {
        axis = std::make_unique<gimbal::MpcController>(options_.mpc);
      }
    }
  }

  void GimbalController::init() {
    active_ = false;
    previous_ns_ = 0;
    for (auto& axis : pid_) {
      axis.reset();
    }
    for (auto& axis : mpc_) {
      if (axis) {
        axis->reset();
      }
    }
  }

  double GimbalController::getFreq() const noexcept {
    return options_.geometry.frequency_hz;
  }

  core::TargetPredictionRequest GimbalController::predictionRequest(
      core::Timestamp now_ns) const {
    if (!options_.use_mpc) {
      return {now_ns, 10000000, 1};
    }
    return {
        now_ns,
        static_cast<core::Timestamp>(std::llround(options_.mpc.step_s * 1e9)),
        static_cast<std::size_t>(options_.mpc.horizon + 1)};
  }

  core::AimSolution GimbalController::solve(
      const core::TargetPrediction& target, const core::ObserverState& observer,
      core::Timestamp now_ns) {
    core::AimSolution solution;
    solution.header = {now_ns, observer.header.sequence,
                       observer.header.session, core::Frame::kBase};
    solution.track_id = target.track_id;
    solution.control_mode = core::AimControlMode::kVelocity;
    solution.status = core::DataStatus::kInvalid;
    const auto fail = [&] {
      init();
      return solution;
    };
    const auto& feedback = observer.gimbal;
    const auto& base = observer.base_pose;
    if ((active_ && now_ns <= previous_ns_)
        || !validInput(target, observer, now_ns, options_.max_feedback_age_s)) {
      return fail();
    }
    double dt = 1 / getFreq();
    if (active_ && track_id_ == target.track_id
        && target_session_ == target.header.session
        && observer_session_ == observer.header.session
        && gimbal_session_ == feedback.header.session
        && frame_ == target.header.frame
        && seconds(now_ns, previous_ns_) <= options_.reset_interval_s) {
      dt = seconds(now_ns, previous_ns_);
    } else {
      init();
    }

    const core::Vec3d offset(options_.geometry.gimbal_offset_m[0],
                             options_.geometry.gimbal_offset_m[1],
                             options_.geometry.gimbal_offset_m[2]);
    std::array<gimbal::AxisReference, 2> current;
    // PID 取序列首点；MPC 同样以首点为当前参考，再使用后续模型预测点。
    if (!pointReference(target.points.front(), base, offset, current)) {
      return fail();
    }
    // 仅将云台反馈对齐控制时刻；目标当前/未来状态由预测器统一提供。
    const double age = seconds(now_ns, feedback.header.stamp_ns);
    const std::array<double, 2> rate{feedback.yaw_rate_rps,
                                     feedback.pitch_rate_rps};
    const std::array<double, 2> angle{feedback.yaw + rate[0] * age,
                                      feedback.pitch + rate[1] * age};
    std::array<double, 2> error{
        std::remainder(current[0].angle_rad - angle[0], 2 * kPi),
        current[1].angle_rad - angle[1]};
    std::array<double, 2> command{};
    if (options_.use_mpc) {
      std::array<std::vector<gimbal::AxisReference>, 2> references;
      if (!predictiveReferences(target, base, offset, angle, current,
                                predictionRequest(now_ns), references)) {
        return fail();
      }
      for (int axis = 0; axis < 2; ++axis) {
        const auto result = mpc_[axis]->step(rate[axis], references[axis],
                                             options_.max_rate_rps[axis]);
        if (!result.valid) {
          return fail();
        }
        command[axis] = result.rate_rps;
      }
    } else {
      for (int axis = 0; axis < 2; ++axis) {
        command[axis] = pid_[axis].step(error[axis], current[axis].rate_rps,
                                        rate[axis], dt,
                                        options_.max_rate_rps[axis]);
      }
    }
    if (!std::isfinite(command[0]) || !std::isfinite(command[1])) {
      return fail();
    }
    const auto validity = static_cast<core::Timestamp>(
        options_.geometry.validity_s * 1e9);
    if (now_ns > std::numeric_limits<core::Timestamp>::max() - validity) {
      return fail();
    }
    // 控制有效期不得延长输入反馈的最大年龄，避免下游继续执行过期指令。
    const double remaining = options_.max_feedback_age_s
                           - std::max(seconds(now_ns, observer.header.stamp_ns),
                                      seconds(now_ns, target.header.stamp_ns));
    solution.valid_until_ns = std::min(
        target.valid_until_ns,
        now_ns
            + std::min(validity,
                       static_cast<core::Timestamp>(remaining * 1e9)));
    if (solution.valid_until_ns <= now_ns) {
      return fail();
    }
    solution.yaw_rad = current[0].angle_rad;
    solution.pitch_rad = current[1].angle_rad;
    solution.yaw_rate_rps = command[0];
    solution.pitch_rate_rps = command[1];
    solution.status = core::DataStatus::kValid;
    active_ = true;
    previous_ns_ = now_ns;
    track_id_ = target.track_id;
    target_session_ = target.header.session;
    observer_session_ = observer.header.session;
    gimbal_session_ = feedback.header.session;
    frame_ = target.header.frame;
    return solution;
  }
}  // namespace pure::autoaim::detail
