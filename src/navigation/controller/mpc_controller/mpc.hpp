#pragma once

#include <optional>
#include <vector>

#include "data/type_alias.hpp"

namespace pure::controller::mpc {
  /** @brief 全向底盘线性 MPC 参数；时间单位 s，状态为世界系 x/y/yaw。 */
  struct Options {
    int horizon{20};              ///< 预测步数，[2,100]。
    int iterations{120};          ///< 投影梯度迭代上限，[1,2000]。
    double step_s{0.05};          ///< 模型固定离散步长。
    double position_weight{15};   ///< 平面位置误差权重。
    double heading_weight{4};     ///< 连续航向误差权重。
    double velocity_weight{0.2};  ///< 参考速度误差权重。
    double slew_weight{0.5};      ///< 相邻输入差权重。
    double terminal_weight{3};    ///< 终端状态权重倍数。
    double tolerance{1e-5};       ///< 输入迭代变化收敛阈值。
  };

  /** @brief 模型参考点；pose=(x,y,连续 yaw)，velocity=(vx,vy,wz)。 */
  struct Reference {
    core::Vec3d pose{core::Vec3d::Zero()};
    core::Vec3d velocity{core::Vec3d::Zero()};
  };

  /** @brief 一次优化结果；速度为世界系，predicted 不含初始状态。 */
  struct Solution {
    bool valid{false};
    core::Vec3d velocity{core::Vec3d::Zero()};
    std::vector<core::Vec3d> predicted;
    double residual{0};  ///< 最后一次投影迭代输入变化的无穷范数。
  };

  /**
   * @brief 以投影梯度求解凸二次全向速度跟踪问题，独占实例且非线程安全。
   * @note x[k+1]=x[k]+dt*u[k]；平移速度为圆盘约束，角速度为区间约束。
   *       保留上次可行输入序列作热启动；无效输入返回无效零速。
   */
  class Solver {
  public:
    /** @brief 校验参数并分配预测域；非法参数抛 invalid_argument。 */
    explicit Solver(Options options = {});
    /** @brief 清除热启动和上一控制量，用于重置、换任务及拒绝输入。 */
    void reset();
    /** @brief 切换航向策略时清除角速度历史，保留平移热启动。 */
    void resetHeading();
    /**
     * @brief 求解 horizon 个参考点的约束跟踪。
     * @param initial 世界系平面状态，航向须与参考连续展开。
     * @param reference 恰好 horizon 个参考点，所有值须有限。
     * @param max_speed 平移速度上限，m/s，必须正且有限。
     * @param max_yaw_rate 角速度上限，rad/s，必须正且有限。
     * @param fixed_yaw_rate 小陀螺预测域内的角速度，rad/s，须在上限内。
     */
    Solution solve(const core::Vec3d& initial,
                   const std::vector<Reference>& reference, double max_speed,
                   double max_yaw_rate,
                   std::optional<double> fixed_yaw_rate = std::nullopt);

  private:
    Options options_;
    std::vector<core::Vec3d> inputs_;
    core::Vec3d previous_{core::Vec3d::Zero()};
  };
}  // namespace pure::controller::mpc
