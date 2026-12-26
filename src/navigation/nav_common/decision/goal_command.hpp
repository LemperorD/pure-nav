#pragma once

#include <filesystem>
#include <optional>
#include <string>

#include "data/nav_ds.hpp"

namespace pure::app {
  /**
   * @brief Web 原子任务信箱的单线程读取器；首次接管后过期/损坏保持停车。
   * @note 仅决策线程调用；请求文件最多 4096 字节，时间使用主机墙钟 ms。
   */
  class GoalMailbox {
  public:
    /** @brief 仅接受本读取器创建后签发的新任务，防止进程重启重放。 */
    GoalMailbox();
    /** @brief 使用指定 Unix 毫秒启动水位，供确定性测试及仿真调用。 */
    explicit GoalMailbox(std::int64_t minimum_issue_ms);
    /**
     * @brief 读取并校验目标请求，无请求且从未接管时返回 nullopt。
     * @param path 固定信箱路径，通常为 snapshot 路径加 .goal.json。
     * @param state 当前定位，目标必须匹配其 session/frame。
     * @param wall_ms 当前 Unix 毫秒。
     * @param now_ns 当前主机单调时间，用于目标消息期限。
     * @return 已接管时返回 GoTo 或 Hold，不自动恢复旧决策目标。
     */
    std::optional<core::NavigationGoal> poll(const std::filesystem::path& path,
                                             const core::NavigationState& state,
                                             std::int64_t wall_ms,
                                             core::Timestamp now_ns);
    /**
     * @brief 读取并校验底盘运动模式请求（<snapshot>.motion.json），独立于目标。
     * @param path 固定运动模式信箱路径，通常为 snapshot 路径加 .motion.json。
     * @param state 当前定位，请求必须匹配其 session/frame。
     * @param wall_ms 当前 Unix 毫秒。
     * @return 有新合法切换请求时返回对应 ChassisMotion，否则返回 nullopt。
     */
    std::optional<core::ChassisMotion> pollMotion(
        const std::filesystem::path& path, const core::NavigationState& state,
        std::int64_t wall_ms);
    /** @brief 返回最近请求结果，供调试快照显示。 */
    const std::string& status() const noexcept {
      return status_;
    }

  private:
    std::int64_t minimum_issue_ms_;
    std::uint64_t last_id_{0};
    std::uint64_t last_motion_id_{0};
    std::optional<core::NavigationGoal> active_;
    std::int64_t expires_ms_{0};
    std::string status_{"idle"};
  };
}  // namespace pure::app
