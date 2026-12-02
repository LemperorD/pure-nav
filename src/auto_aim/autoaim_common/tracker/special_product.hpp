#pragma once

#include <optional>

#include "factory/autoaim_factory.hpp"
#include "predictor/outpost.hpp"
#include "predictor/rune_motion.hpp"

namespace pure::autoaim::detail {
  /** @brief 专用固定目标预测器；不与四板整车共享轨迹或滤波状态。 */
  class SpecialTracker final : public core::ITracker {
  public:
    /** @brief 独立产品模式，由工厂固定，不根据检测类别猜测大小符。 */
    enum class Kind { kOutpost, kSmallRune, kLargeRune };
    /** @brief 相机几何、生命周期与算法参数，长度单位 m、时间单位 s。 */
    struct Options {
      Kind kind{Kind::kOutpost};
      double frequency_hz{100}, max_prediction_s{0.25};
      double min_confidence{0.5}, max_reprojection_error_px{5};
      double prediction_horizon_s{0.1};
      std::uint64_t min_tracking_frames{5};
      std::array<double, 2> armor_size_m{0.135, 0.055};  ///< 前哨板尺寸。
      double rune_radius_m{0.7}, rune_half_width_m{0.15},
          rune_half_height_m{0.15};
      double center_gate_m{0.5},
          radius_gate_m{0.2};  ///< 符心和半径量测门限，m。
      predictor::OutpostOptions outpost;
      predictor::RuneMotionOptions motion;
    };
    /** @brief 保存并校验快照；不访问模型或设备。 */
    explicit SpecialTracker(Options options);
    /** @brief 清空本实例状态。 */
    void init() override;
    /** @brief 返回建议处理频率，Hz，不创建线程。 */
    double getFreq() const noexcept override;
    /**
     * @brief 同帧检测、标定和同步观察者更新专用目标。
     * @note 须使用 kMap/kOdom 连续参考系。重复、乱序或无效快照返回 lost
     * 且不污染历史；来源变化/超期重新建轨。颜色白板不用于首次建前哨轨。
     * 符只接受 DetectionKind::kRune 的未击打类 0，激活类 1/2 不参与瞄准。
     * TargetState.pose 为当前靶位，扩展字段提供非线性未来位置。
     */
    core::TargetState track(const core::AutoAimInput& input,
                            const core::DetectionFrame& detections) override;

    /** @brief 按本预测器运动模型生成当前及未来状态，不推进估计历史。 */
    core::TargetPrediction predict(
        const core::TargetPredictionRequest& request) const override;

  private:
    core::TargetState update(const core::AutoAimInput& input,
                             const core::DetectionFrame& detections);
    core::TargetState latest_;
    void clear();
    bool updateOutpost(const core::AutoAimInput& input,
                       const core::DetectionFrame& detections);
    bool updateRune(const core::AutoAimInput& input,
                    const core::DetectionFrame& detections);
    core::TargetState output(const core::AutoAimInput& input,
                             bool accepted) const;
    Options options_;
    predictor::OutpostFilter outpost_;
    predictor::RuneMotion motion_;
    bool initialized_{false};
    std::uint64_t id_{0}, accepted_frames_{0};
    std::optional<core::Timestamp> last_stamp_, last_observation_;
    core::DataHeader image_source_, observer_source_;
    core::Vec3d center_{core::Vec3d::Zero()}, normal_{core::Vec3d::UnitX()};
    double confidence_{0};
  };
}  // namespace pure::autoaim::detail
