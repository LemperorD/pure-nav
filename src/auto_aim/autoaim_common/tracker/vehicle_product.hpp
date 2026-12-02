#pragma once

#include <array>
#include <optional>
#include <vector>

#include "factory/autoaim_factory.hpp"
#include "predictor/vehicle_ekf.hpp"

namespace pure::autoaim::detail {

  /** @brief 四角点 PnP、输入时序校验与整车 EKF 的 core 接入产品。 */
  class VehicleEkfTracker final : public core::ITracker {
  public:
    /** @brief 工厂校验后持有的配置快照，所有尺寸均为实物角点间距。 */
    struct Options {
      predictor::VehicleEkfOptions filter;  ///< 内核配置。
      double frequency_hz{100};  ///< 建议事件处理频率，不创建后台线程。
      std::array<double, 2> small_armor_size_m{0.135, 0.055};  ///< 小板宽高 m。
      std::array<double, 2> large_armor_size_m{0.23, 0.055};   ///< 大板宽高 m。
      std::vector<int> large_class_ids{1};  ///< 大板模型类别，不猜测物理尺寸。
      double max_reprojection_error_px{3};  ///< PnP RMS 门限，px。
      double min_confidence{0.3};           ///< 检测置信度下限。
      double max_prediction_s{0.3};  ///< 距最后有效量测的最长预测时间，s。
      std::uint64_t min_tracking_frames{3};  ///< 获取到跟踪的最少有效帧数。
    };

    /** @brief 保存配置并校验；不访问相机、设备或模型文件。 */
    explicit VehicleEkfTracker(Options options);
    /** @brief 清空跟踪器，下一观测开始新会话内轨迹。 */
    void init() override;
    /** @brief 返回建议处理频率，Hz。 */
    double getFreq() const noexcept override;
    /**
     * @brief 用同帧四角点更新整车状态，并输出四面估计和几何不确定度。
     * @note 图像与检测的时间/序号/session 必须完全相同，观察者和云台须
     * 插值到图像时刻。参考系须为连续的、重力对齐的 kMap/kOdom；坏快照
     * 返回 kLost 且不污染滤波。源 session/参考系变化或超期后重新建轨。
     * 缺角点不以外接框补造朝向；检测失败只在期限内预测。首次只接受颜色
     * 0/1 的四板类别 0..5，白板仅可延续同类别已知轨迹。
     * TargetState.pose/velocity 是选定面的状态，整车中心见 vehicle。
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
    std::vector<predictor::ArmorObservation> observations(
        const core::AutoAimInput& input,
        const core::DetectionFrame& detections) const;
    core::TargetState output(const core::DataHeader& header,
                             core::TrackingState tracking,
                             double confidence) const;
    Options options_;
    predictor::VehicleEkf filter_;
    bool initialized_{false};
    std::uint64_t track_id_{0}, accepted_frames_{0};
    std::optional<core::Timestamp> last_stamp_, last_observation_;
    core::DataHeader image_source_, observer_source_;
  };

}  // namespace pure::autoaim::detail
