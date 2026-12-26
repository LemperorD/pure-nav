#pragma once

#include <string>
#include <vector>

#include "data/nav_ds.hpp"

namespace pure::simulation {
  /**
   * @brief 单条定时底盘运动模式切换事件。
   * @note spin_rate_rps 为 0 表示切回 kPathNormal；非零表示切入 kSpin。
   */
  struct MotionScheduleEvent {
    double time_s{0.0};
    core::ChassisMotion motion{};
  };

  /**
   * @brief 确定性、单线程的定时底盘运动模式调度器。
   * @note 格式示例："0:4.0,5:0,8:-3.0,12:0"；时间严格递增且非负。
   */
  class MotionSchedule {
  public:
    /**
     * @brief 解析逗号分隔的 "<time_s>:<rate_rps>" 调度字符串。
     * @param[in] spec 调度文本，空字符串表示无定时切换。
     * @return 解析后的 MotionSchedule。
     * @throws std::invalid_argument
     * 格式错误、非有限值、负时间或非严格递增时抛出。
     */
    static MotionSchedule parse(const std::string& spec);

    /// @brief 是否未配置任何定时切换事件。
    bool empty() const noexcept {
      return events_.empty();
    }

    /// @brief 事件总数。
    std::size_t size() const noexcept {
      return events_.size();
    }

    /**
     * @brief 消费所有 time_s <= sim_time_s 的到期事件，更新当前模式。
     * @param[in] sim_time_s 当前仿真时间，单位 s（起算于落地稳定之后）。
     * @param[in,out] current 当前底盘运动模式；仅当有到期事件时改写。
     * @return 本次是否应用了至少一条切换事件。
     */
    bool advance(double sim_time_s, core::ChassisMotion& current) noexcept;

  private:
    std::vector<MotionScheduleEvent> events_;
    std::size_t cursor_{0};
  };
}  // namespace pure::simulation
