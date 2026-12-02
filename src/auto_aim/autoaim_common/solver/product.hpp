#pragma once

#include <array>

#include "factory/autoaim_factory.hpp"

namespace pure::autoaim::detail {

  /** @brief 几何云台解算产品，包装 gimbal 目录的角度解算内核。 */
  class GimbalSolver final : public core::IAimSolver {
  public:
    /** @brief 工厂已校验的产品参数快照。 */
    struct Options {
      std::array<double, 3> gimbal_offset_m{0, 0, 0};  ///< 云台在 base 位置。
      double frequency_hz{100};                        ///< 建议调度频率。
      double validity_s{0.1};                          ///< 解算结果有效时长。
    };

    /** @brief 使用已校验的参数构造产品。 */
    explicit GimbalSolver(Options options);

    /** @brief 初始化解算产品；本产品无跨帧状态。 */
    void init() override;

    /** @brief 返回建议调度频率，单位 Hz。 */
    double getFreq() const noexcept override;

    /** @brief 取预测序列首点解算 base 系角度，单位 rad；无效输入返回无效解。 */
    core::AimSolution solve(const core::TargetPrediction& target,
                            const core::ObserverState& observer,
                            core::Timestamp now_ns) override;

  private:
    Options options_;
  };

}  // namespace pure::autoaim::detail
