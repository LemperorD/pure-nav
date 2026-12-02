#pragma once

#include <Eigen/Core>
#include <vector>

namespace pure::autoaim::gimbal {
  /** @brief 单轴云台速度环一阶响应模型的有限时域 MPC 参数。 */
  struct MpcOptions {
    int horizon{20};               ///< 预测步数，[2,80]。
    int iterations{300};           ///< 盒约束坐标下降迭代上限，[1,2000]。
    double step_s{0.01};           ///< 模型步长，s。
    double response_time_s{0.04};  ///< 设备速度环时间常数，s，需实测标定。
    double angle_weight{100};      ///< 角度跟踪误差权重。
    double rate_weight{1};         ///< 角速度跟踪误差权重。
    double effort_weight{0.05};    ///< 指令幅值权重，须大于零以保证严格凸。
    double slew_weight{0.2};       ///< 相邻指令差的软惩罚，非加速度硬约束。
    double terminal_weight{3};     ///< 终端跟踪权重倍数。
    double tolerance{1e-5};        ///< 对角缩放投影梯度残差阈值，rad/s。
  };

  /** @brief 预测时刻的参考，角度须相对当前角连续展开。 */
  struct AxisReference {
    double angle_rad{0};  ///< 相对当前反馈角的角度，rad。
    double rate_rps{0};   ///< 目标角速度，rad/s。
  };

  /** @brief 优化结果；不收敛或数值异常时 valid=false、rate_rps=0。 */
  struct MpcResult {
    bool valid{false};
    double rate_rps{0};
    double residual{0};  ///< 对角缩放投影梯度的无穷范数。
  };

  /**
   * @brief 以有界角速度为输入，预测角度与实际速度的单轴 MPC。
   * @note 无 core/设备依赖，实例独占状态且非线程安全。
   */
  class MpcController {
  public:
    /** @brief 构造并预计算凸 QP；非法参数抛出 std::invalid_argument。 */
    explicit MpcController(MpcOptions options);
    /** @brief 清除热启动和前次指令。 */
    void reset();
    /**
     * @brief 求解固定时域 QP，输入限幅在优化中施加。
     * @param[in] measured_rate 当前速度反馈，rad/s。
     * @param[in] reference 后续 horizon 个预测时刻（不含当前）的参考。
     * @param[in] max_rate_rps 速度指令绝对值上限，rad/s。
     * @return 首步速度指令及收敛状态；失败时重置热启动。
     */
    MpcResult step(double measured_rate,
                   const std::vector<AxisReference>& reference,
                   double max_rate_rps);

  private:
    MpcOptions options_;
    Eigen::Matrix2d transition_;
    Eigen::MatrixXd angles_, rates_, hessian_;
    Eigen::VectorXd free_angles_, free_rates_, warm_;
    double previous_rate_{0};
  };
}  // namespace pure::autoaim::gimbal
