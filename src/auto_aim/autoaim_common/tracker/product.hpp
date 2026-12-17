#pragma once

#include <array>
#include <cstdint>
#include <optional>

#include "factory/autoaim_factory.hpp"
#include "predictor/constant_velocity.hpp"

namespace pure::autoaim::detail {

  /** @brief 恒速卡尔曼跟踪产品，包装 predictor 目录的滤波与三角化内核。 */
  class ConstantVelocityTracker final : public core::ITracker {
  public:
    /** @brief 工厂已校验的产品参数快照。 */
    struct Options {
      std::array<double, 2> target_size_m{0.135, 0.055};  ///< 目标宽高 m。
      double frequency_hz{30};                            ///< 建议调度频率。
      double max_prediction_s{0.3};    ///< 无观测最长预测时长。
      double process_noise{5.0};       ///< 加速度过程噪声，m/s²。
      double measurement_noise{0.05};  ///< 位置测量噪声，m。
      double gate_distance_m{1.0};     ///< 关联门限，m。
      double min_confidence{0.3};      ///< 采用检测的最低置信度。
      bool lidar_assist{false};        ///< 视觉丢失时启用雷达动态航迹辅助。
      double lidar_max_age_s{0.3};     ///< 雷达快照最大年龄，s。
      double lidar_association_gate_m{1.0};  ///< 与视觉航迹的关联门限，m。
      double lidar_velocity_noise_mps{0.3};  ///< 雷达速度伪量测标准差，m/s。
      double lidar_max_hold_s{1.2};  ///< 视觉丢失后最长辅助保持时间，s。
    };

    /** @brief 使用已校验的参数构造滤波器。 */
    explicit ConstantVelocityTracker(Options options);

    /** @brief 重置滤波器、跟踪身份与观测时间。 */
    void init() override;

    /** @brief 返回建议调度频率，单位 Hz。 */
    double getFreq() const noexcept override;

    /** @brief 更新目标估计；必须先初始化，输入时间使用单调时钟。 */
    core::TargetState track(const core::AutoAimInput& input,
                            const core::DetectionFrame& detections) override;

    /** @brief 按本预测器运动模型生成当前及未来状态，不推进估计历史。 */
    core::TargetPrediction predict(
        const core::TargetPredictionRequest& request) const override;

  private:
    core::TargetState update(const core::AutoAimInput& input,
                             const core::DetectionFrame& detections);
    core::TargetState latest_;
    /** @brief 将相机系点变换到观察者消息头参考系，单位 m。 */
    std::optional<core::Vec3d> toReference(const core::AutoAimInput& input,
                                           const core::Vec3d& point) const;

    Options options_;
    bool initialized_{false};
    std::uint64_t track_id_{0};
    std::optional<core::Timestamp> last_now_ns_;
    std::optional<core::Timestamp> last_obs_ns_;
    predictor::Filter filter_;
  };

}  // namespace pure::autoaim::detail
