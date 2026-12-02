#pragma once

namespace pure::autoaim::gimbal {
  /** @brief 单轴角度 PID 的参数，输出为设备速度环的角速度指令。 */
  struct PidOptions {
    double kp{8};                  ///< 角度比例增益，1/s。
    double ki{1};                  ///< 角度积分增益，1/s²。
    double kd{0.1};                ///< 角速度误差增益，无量纲。
    double integral_limit_rps{1};  ///< 积分项幅值限制，rad/s。
  };

  /** @brief 单轴 PID，含参考速度前馈及条件积分抗饱和，实例非线程安全。 */
  class PidController {
  public:
    /** @brief 构造控制器；参数由接入层校验。 */
    explicit PidController(PidOptions options);
    /** @brief 清除积分，换目标或输入失效后调用。 */
    void reset();
    /**
     * @brief 计算有界角速度；微分项使用反馈速度，避免目标角阶跃微分冲击。
     * @param[in] error 最短路径角度误差，rad，由调用者处理 yaw 环绕。
     * @param[in] reference_rate 目标角速度，rad/s。
     * @param[in] measured_rate 当前角速度，rad/s。
     * @param[in] dt_s 实际采样间隔，s，须为正且有限。
     * @param[in] max_rate_rps 指令幅值上限，rad/s，须为正且有限。
     * @return 角速度指令，rad/s；参数或计算非有限时重置并返回 NaN。
     */
    double step(double error, double reference_rate, double measured_rate,
                double dt_s, double max_rate_rps);

  private:
    PidOptions options_;
    double integral_rps_{0};
  };
}  // namespace pure::autoaim::gimbal
