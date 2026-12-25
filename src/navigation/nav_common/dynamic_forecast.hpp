#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "data/nav_ds.hpp"

namespace pure::navigation::detail {
  /// @brief 动态障碍时间轴构造参数。
  struct DynamicPredictionOptions {
    double step_s{0.05};           ///< 预测帧间隔，s。
    double horizon_s{2.0};         ///< 最大预测时长，s。
    double velocity_decay_s{0.0};  ///< 速度指数衰减时间常数，s；0 表示恒速。
    double max_speed_mps{5.0};     ///< 对外预测的速度上限，m/s。
  };

  /// @brief 单个障碍在某个预测时刻的几何状态。
  struct DynamicPredictionObstacle {
    std::size_t source{0};      ///< 对应输入 obstacles 的下标。
    std::uint64_t track_id{0};  ///< 输入跟踪身份；0 表示未提供。
    core::Vec3d position{core::Vec3d::Zero()};  ///< 预测时刻的包围球中心，m。
    core::Vec3d velocity{core::Vec3d::Zero()};  ///< 该时刻的预测速度，m/s。
    double radius_m{0};                         ///< 包围球半径，m。
    bool confirmed{true};                       ///< 是否按运动模型外推。
  };

  /// @brief 一个绝对时刻的预测快照。
  struct DynamicPredictionFrame {
    core::Timestamp stamp_ns{0};                       ///< 预测时刻，ns。
    std::vector<DynamicPredictionObstacle> obstacles;  ///< 与输入同序。
  };

  /**
   * @brief 将感知层的跟踪列表展开为当前帧加未来帧的时间轴。
   * @note 未确认目标只做静态保底；已确认目标按衰减速度外推。时间轴长度
   *       固定为 options.horizon_s；单个障碍超过自身 valid_until_ns 后
   *       冻结在最后外推位置并线性膨胀半径，消费者按障碍逐一处理而不要求
   *       全体覆盖。所有帧与输入障碍保持相同顺序，positionAt() /
   *       radiusAt() 可按时标插值。
   */
  struct DynamicPrediction {
    core::DataHeader header;                     ///< 时间轴起点及其坐标系。
    std::vector<DynamicPredictionFrame> frames;  ///< 当前帧在前，时间递增。
    double step_s{0};                            ///< 名义帧间隔，s。
    double horizon_s{0};                         ///< 实际覆盖时长，s。
    double max_speed_mps{0};  ///< 距离门控使用的障碍最高速度，m/s。
    bool valid{false};        ///< 输入是否完整可信。

    /// @brief 时间轴是否覆盖 [0, time_s]，并允许在该时刻查询。
    bool covers(double time_s) const noexcept {
      return valid && time_s >= 0 && time_s <= horizon_s + 1e-9;
    }

    /**
     * @brief 查询某个障碍在相对时刻 time_s 的包围球中心。
     * @param[in] obstacle 输入障碍下标。
     * @param[in] time_s 相对时间轴起点的秒数，必须被 covers() 覆盖。
     * @param[out] position 预测位置，m。
     * @return 覆盖或下标无效时返回 false，且不修改 position。
     */
    bool positionAt(std::size_t obstacle, double time_s,
                    core::Vec3d& position) const {
      if (!covers(time_s) || frames.empty()
          || obstacle >= frames.front().obstacles.size()) {
        return false;
      }
      const auto target = header.stamp_ns
                        + static_cast<core::Timestamp>(
                              std::llround(time_s * 1e9));
      auto upper = std::lower_bound(
          frames.begin(), frames.end(), target,
          [](const DynamicPredictionFrame& frame, core::Timestamp stamp) {
            return frame.stamp_ns < stamp;
          });
      if (upper == frames.begin()) {
        position = upper->obstacles[obstacle].position;
        return true;
      }
      if (upper == frames.end()) {
        position = frames.back().obstacles[obstacle].position;
        return true;
      }
      const auto& high = *upper;
      const auto& low = *(upper - 1);
      if (high.stamp_ns == low.stamp_ns) {
        position = low.obstacles[obstacle].position;
        return true;
      }
      const double ratio = static_cast<double>(target - low.stamp_ns)
                         / static_cast<double>(high.stamp_ns - low.stamp_ns);
      position = low.obstacles[obstacle].position * (1. - ratio)
               + high.obstacles[obstacle].position * ratio;
      return true;
    }

    /**
     * @brief 查询某个障碍在相对时刻 time_s 的包围球半径。
     * @param[in] obstacle 输入障碍下标。
     * @param[in] time_s 相对时间轴起点的秒数，必须被 covers() 覆盖。
     * @param[out] radius 预测半径，m。
     * @return 覆盖或下标无效时返回 false，且不修改 radius。
     */
    bool radiusAt(std::size_t obstacle, double time_s, double& radius) const {
      if (!covers(time_s) || frames.empty()
          || obstacle >= frames.front().obstacles.size()) {
        return false;
      }
      const auto target = header.stamp_ns
                        + static_cast<core::Timestamp>(
                              std::llround(time_s * 1e9));
      auto upper = std::lower_bound(
          frames.begin(), frames.end(), target,
          [](const DynamicPredictionFrame& frame, core::Timestamp stamp) {
            return frame.stamp_ns < stamp;
          });
      if (upper == frames.begin()) {
        radius = upper->obstacles[obstacle].radius_m;
        return true;
      }
      if (upper == frames.end()) {
        radius = frames.back().obstacles[obstacle].radius_m;
        return true;
      }
      const auto& high = *upper;
      const auto& low = *(upper - 1);
      if (high.stamp_ns == low.stamp_ns) {
        radius = low.obstacles[obstacle].radius_m;
        return true;
      }
      const double ratio = static_cast<double>(target - low.stamp_ns)
                         / static_cast<double>(high.stamp_ns - low.stamp_ns);
      radius = low.obstacles[obstacle].radius_m * (1. - ratio)
             + high.obstacles[obstacle].radius_m * ratio;
      return true;
    }
  };

  /**
   * @brief 由感知层跟踪列表构造时间索引预测。
   * @param[in] obstacles 同一坐标系、会话下的跟踪目标。
   * @param[in] now 当前单调时间，ns；不得早于任一观测时刻。
   * @param[in] options 帧间隔、时长与速度衰减参数。
   * @return 输入非法或预算耗尽时 valid=false；无目标时仍返回有效空时间轴。
   * @note 时间轴长度固定为 options.horizon_s，不再用全体障碍 valid_until_ns
   *       的最小值截断。单个障碍超过自身 valid_until_ns 后冻结在最后外推
   *       位置，半径按 max_speed_mps × 超出时长线性膨胀并设 +0.5 m 上限，
   *       作保守处理；这样一条失联航迹不会拖垮整个预测时域。
   */
  inline DynamicPrediction buildDynamicPrediction(
      const std::vector<core::DynamicObstacle>& obstacles, core::Timestamp now,
      const DynamicPredictionOptions& options = {}) {
    DynamicPrediction result;
    result.header.stamp_ns = now;
    if (!(options.step_s > 0) || !(options.horizon_s > 0)
        || options.step_s > options.horizon_s
        || !std::isfinite(options.velocity_decay_s)
        || options.velocity_decay_s < 0 || !std::isfinite(options.max_speed_mps)
        || options.max_speed_mps <= 0) {
      return result;
    }
    for (const auto& obstacle : obstacles) {
      if (!obstacle.position.allFinite() || !obstacle.velocity.allFinite()
          || !std::isfinite(obstacle.radius_m) || obstacle.radius_m <= 0
          || obstacle.header.stamp_ns > now) {
        return result;
      }
      if (!obstacles.empty()) {
        if (obstacle.header.frame != obstacles.front().header.frame
            || obstacle.header.session != obstacles.front().header.session) {
          return result;
        }
      }
    }
    if (!obstacles.empty()) {
      result.header = obstacles.front().header;
      result.header.stamp_ns = now;
    }
    result.horizon_s = options.horizon_s;
    result.max_speed_mps = options.max_speed_mps;
    result.step_s = options.step_s;
    std::vector<double> times;
    for (double t = 0; t < result.horizon_s - 1e-9; t += options.step_s) {
      times.push_back(t);
    }
    if (times.empty() || result.horizon_s - times.back() > 1e-9) {
      times.push_back(result.horizon_s);
    }
    result.frames.reserve(times.size());
    for (const double time_s : times) {
      DynamicPredictionFrame frame;
      frame.stamp_ns = now
                     + static_cast<core::Timestamp>(std::llround(time_s * 1e9));
      frame.obstacles.reserve(obstacles.size());
      for (std::size_t i = 0; i < obstacles.size(); ++i) {
        const auto& obstacle = obstacles[i];
        const double age = static_cast<double>(now - obstacle.header.stamp_ns)
                         * 1e-9;
        core::Vec3d velocity = core::Vec3d::Zero();
        if (obstacle.confirmed) {
          velocity = obstacle.velocity;
          const double speed = velocity.norm();
          if (speed > options.max_speed_mps) {
            velocity *= options.max_speed_mps / speed;
          }
        }
        // 该障碍最后一次可信外推：观测后 valid_until_ns 为止。之后冻结
        // 位置、膨胀半径，而不是把一条失联航迹当作消失或无限外推。
        const double trusted_window_s = std::max(
            0., static_cast<double>(obstacle.valid_until_ns
                                    - obstacle.header.stamp_ns)
                    * 1e-9);
        const double trusted_s = std::max(
            0., static_cast<double>(obstacle.valid_until_ns - now) * 1e-9);
        const double past_s = std::min(age, trusted_window_s);
        const double extrapolate_s = std::min(time_s, trusted_s);
        const double travel =
            options.velocity_decay_s > 0
                ? options.velocity_decay_s
                      * (1.
                         - std::exp(-extrapolate_s / options.velocity_decay_s))
                : extrapolate_s;
        DynamicPredictionObstacle predicted;
        predicted.source = i;
        predicted.track_id = obstacle.track_id;
        predicted.position = obstacle.position + velocity * (past_s + travel);
        core::Vec3d frame_velocity = core::Vec3d::Zero();
        if (time_s <= trusted_s) {
          frame_velocity =
              velocity
              * (options.velocity_decay_s > 0
                     ? std::exp(-extrapolate_s / options.velocity_decay_s)
                     : 1.);
        }
        predicted.velocity = frame_velocity;
        predicted.radius_m = obstacle.radius_m;
        if (time_s > trusted_s) {
          predicted.radius_m += std::min(
              .5, options.max_speed_mps * (time_s - trusted_s));
        }
        predicted.confirmed = obstacle.confirmed;
        frame.obstacles.push_back(predicted);
      }
      result.frames.push_back(std::move(frame));
    }
    result.valid = !result.frames.empty();
    return result;
  }
}  // namespace pure::navigation::detail
