#pragma once

#include <array>
#include <memory>
#include <string>

#include "factory/autoaim_factory.hpp"

namespace pure::autoaim {
  /** @brief 同一输入快照的整车、前哨站、小符、大符四路结果。 */
  struct ParallelTargets {
    std::array<core::TargetState, 4>
        targets;  ///< 下标对应 AutoAimMode；非零轨迹号高两位编码模式。
    core::DetectionFrame
        rune_detections;  ///< 独立符模型输出，可用于日志和调试。
    /** @brief 返回显式模式对应结果；非法模式抛 invalid_argument。 */
    const core::TargetState& selected(core::AutoAimMode mode) const;
  };
  /**
   * @brief 四路专用预测器运行器；装甲板检测复用，符检测为独立实例。
   * @note process 不可重入。每个产品由一个任务独占，异步任务全部 join
   * 后返回；输入快照只读且不跨帧积压。init 才访问符模型/推理设备。
   */
  class ParallelPredictors {
  public:
    /** @brief 构造并校验工厂，算法名称错误抛 invalid_argument。 */
    ParallelPredictors(const std::string& vehicle_algorithm,
                       const std::string& rune_detector_algorithm);
    /** @brief 注入独立产品，供设备适配与无 SDK 合同测试；类型不符抛异常。 */
    ParallelPredictors(
        std::array<std::unique_ptr<core::IAutoAimProduct>, 4> trackers,
        std::unique_ptr<core::IAutoAimProduct> rune_detector);
    /** @brief 初始化四路预测器和专用符检测；失败显式抛异常。 */
    void init();
    /** @brief 同帧更新所有目标，无论当前输出模式为何。 */
    ParallelTargets process(const core::AutoAimInput& input,
                            const core::DetectionFrame& armor_detections);
    /** @brief 对选定模式只读生成预测序列，保留与 process 一致的模式轨迹号。 */
    core::TargetPrediction predict(
        core::AutoAimMode mode,
        const core::TargetPredictionRequest& request) const;

  private:
    std::array<std::unique_ptr<core::IAutoAimProduct>, 4> trackers_;
    std::unique_ptr<core::IAutoAimProduct> rune_detector_;
    bool initialized_{false};
  };
}  // namespace pure::autoaim
