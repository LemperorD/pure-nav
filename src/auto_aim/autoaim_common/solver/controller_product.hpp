#pragma once

#include <array>
#include <memory>

#include "autoaim_common/solver/product.hpp"
#include "gimbal/mpc_controller.hpp"
#include "gimbal/pid_controller.hpp"

namespace pure::autoaim::detail {
  /**
   * @brief 双轴云台闭环产品，复用几何瞄准并输出显式速度模式指令。
   * @note 单线程调用；init、输入失效、目标/会话切换及长间隔会清除历史。
   */
  class GimbalController final : public core::IAimSolver {
  public:
    /** @brief 由工厂校验的参数，轴数组顺序为 yaw、pitch。 */
    struct Options {
      GimbalSolver::Options geometry;
      bool use_mpc{false};
      std::array<double, 2> max_rate_rps{6, 4};  ///< 速度指令幅值，rad/s。
      double max_feedback_age_s{0.1};            ///< 输入及反馈最大年龄，s。
      double reset_interval_s{0.1};              ///< 控制长间隔重置阈值，s。
      std::array<gimbal::PidOptions, 2> pid;
      gimbal::MpcOptions mpc;
    };

    /** @brief 构造独立控制实例；参数由工厂校验。 */
    explicit GimbalController(Options options);
    /** @brief 清除 PID 积分、MPC 热启动及消息身份。 */
    void init() override;
    /** @brief 返回建议调用频率，Hz；进程仍按输入帧调度。 */
    double getFreq() const noexcept override;
    /** @brief PID 请求一个当前点，MPC 请求 horizon+1 个等间隔状态点。 */
    core::TargetPredictionRequest predictionRequest(
        core::Timestamp now_ns) const override;
    /**
     * @brief 使用同步云台反馈进行闭环控制，无效输入返回无效零速。
     * @note yaw 取最短旋转方向；pitch 使用非周期误差。使用当前 base 位姿
     * 变换预测序列，不包含底盘未来运动、弹道或电机电流环。
     * @param[in] target 同一参考系中有限且未过期的目标。
     * @param[in] observer 含 base 位姿和曝光时刻同步的 kBase 云台反馈。
     * @param[in] now_ns 当前单调时钟，ns，重复或倒退时间使输出失效。
     * @return yaw/pitch 为当前瞄准角参考，速度字段为实际控制指令。
     */
    core::AimSolution solve(const core::TargetPrediction& target,
                            const core::ObserverState& observer,
                            core::Timestamp now_ns) override;

  private:
    Options options_;
    std::array<gimbal::PidController, 2> pid_;
    std::array<std::unique_ptr<gimbal::MpcController>, 2> mpc_;
    bool active_{false};
    core::Timestamp previous_ns_{0};
    std::uint64_t track_id_{0}, target_session_{0}, observer_session_{0},
        gimbal_session_{0};
    core::Frame frame_{core::Frame::kUnknown};
  };
}  // namespace pure::autoaim::detail
