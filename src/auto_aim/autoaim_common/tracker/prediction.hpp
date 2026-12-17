#pragma once

#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include "data/autoaim_ds.hpp"

namespace pure::autoaim::detail {
  /**
   * @brief 以预测器专属采样函数构造公共序列，统一网格、期限和数值检查。
   * @param state 最近一次 track 快照，包括无效快照。
   * @param request 有界的绝对时间采样网格，不能早于估计快照。
   * @param sample 接受距估计时刻的秒数，返回该算法的真实模型预测点。
   * @return 保留估计来源的序列；到期限截断，模型数值异常使全序列失效。
   */
  template <typename Sample>
  core::TargetPrediction buildPrediction(
      const core::TargetState& state,
      const core::TargetPredictionRequest& request, Sample sample) {
    if (request.start_ns < 0 || request.step_ns <= 0 || request.count == 0
        || request.count > 201 || request.step_ns > 2000000000LL
        || static_cast<core::Timestamp>(request.count - 1)
               > 2000000000LL / request.step_ns) {
      throw std::invalid_argument("invalid target prediction grid");
    }
    const auto span = static_cast<core::Timestamp>(request.count - 1)
                    * request.step_ns;
    if (request.start_ns > std::numeric_limits<core::Timestamp>::max() - span) {
      throw std::invalid_argument("target prediction time overflows");
    }
    core::TargetPrediction result;
    result.header = state.header;
    result.track_id = state.track_id;
    result.tracking = state.tracking;
    result.confidence = state.confidence;
    result.valid_until_ns = state.valid_until_ns;
    result.lidar_assisted = state.lidar_assisted;
    if (state.header.stamp_ns < 0 || state.header.frame == core::Frame::kUnknown
        || request.start_ns < state.header.stamp_ns
        || request.start_ns >= state.valid_until_ns
        || (state.tracking != core::TrackingState::kTracking
            && state.tracking != core::TrackingState::kPredicting)) {
      return result;
    }
    result.points.reserve(request.count);
    for (std::size_t i = 0; i < request.count; ++i) {
      const core::Timestamp stamp =
          request.start_ns + static_cast<core::Timestamp>(i) * request.step_ns;
      if (stamp > state.valid_until_ns) {
        break;
      }
      auto point = sample(static_cast<double>(stamp - state.header.stamp_ns)
                          * 1e-9);
      point.stamp_ns = stamp;
      if (!point.pose.position.allFinite() || !point.velocity.allFinite()
          || !point.pose.orientation.coeffs().allFinite()
          || std::abs(point.pose.orientation.norm() - 1) > 1e-6) {
        result.points.clear();
        result.tracking = core::TrackingState::kLost;
        return result;
      }
      result.points.push_back(std::move(point));
    }
    return result;
  }
}  // namespace pure::autoaim::detail
