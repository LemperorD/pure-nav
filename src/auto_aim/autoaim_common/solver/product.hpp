#pragma once

#include <array>

#include "factory/autoaim_factory.hpp"
#include "gimbal/ballistics.hpp"

namespace pure::autoaim::detail {

  /** @brief 几何云台解算产品，包装 gimbal 目录的角度解算内核。 */
  class GimbalSolver final : public core::IAimSolver {
  public:
    /** @brief 工厂已校验的产品参数快照。 */
    struct Options {
      std::array<double, 3> gimbal_offset_m{0, 0, 0};  ///< 云台在 base 位置。
      double frequency_hz{100};                        ///< 建议调度频率。
      double validity_s{0.1};                          ///< 解算结果有效时长。
      bool ballistic{false};                           ///< 是否启用弹道拦截。
      gimbal::BallisticOptions projectile;             ///< 弹丸模型。
      std::array<double, 3> muzzle_offset_m{0, 0, 0};
      ///< 枪口相对云台转轴的 base 系附加偏移，m。
      double fire_tolerance_rad{0};  ///< 发射对准容差，rad。
      double max_target_age_s{0};    ///< 目标观测最大年龄，s。
      double max_feedback_age_s{0};  ///< 云台反馈最大年龄，s。
    };

    /** @brief 使用已校验的参数构造产品。 */
    explicit GimbalSolver(Options options);

    /** @brief 初始化解算产品；本产品无跨帧状态。 */
    void init() override;

    /** @brief 返回建议调度频率，单位 Hz。 */
    double getFreq() const noexcept override;

    /** @brief 弹道模式请求覆盖发射延迟与最大飞行时间的预测网格。 */
    core::TargetPredictionRequest predictionRequest(
        core::Timestamp now_ns) const override;

    /**
     * @brief 解算 base 系云台角度和可选的弹道拦截与发射许可。
     * @param[in] target 预测序列，首点必须为 now_ns。
     * @param[in] observer 当前观察者与云台反馈。
     * @param[in] now_ns 当前单调时钟，ns。
     * @return 无效输入返回无效解；弹道样本不足时回退到几何角度并撤销发射许可。
     */
    core::AimSolution solve(const core::TargetPrediction& target,
                            const core::ObserverState& observer,
                            core::Timestamp now_ns) override;

  private:
    Options options_;
  };

}  // namespace pure::autoaim::detail
