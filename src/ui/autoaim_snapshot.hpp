#pragma once
#include <filesystem>

#include "data/autoaim_ds.hpp"

namespace pure::ui {
  /** @brief 原子发布自瞄诊断 JSON，包含与检测同帧的有界 JPEG 图像。
   * @param path 输出快照路径。
   * @param input 同帧相机与观察者输入，原始缓冲不修改。
   * @param detections 本帧检测。
   * @param prediction 当前跟踪预测。
   * @param solution 当前云台解算结果。
   * @param processing_ms 处理耗时，ms。
   * @param detection_ms 检测耗时，ms。
   * @param simulated 是否来自仿真。
   * @param rendered 仿真输入是否来自真实 Gazebo 渲染；否则标为理想相机。
   * @note 调用者将发布频率限制至 20 Hz；失败抛异常并保留旧快照。
   */
  void writeAutoAimSnapshot(const std::filesystem::path& path,
                            const core::AutoAimInput& input,
                            const core::DetectionFrame& detections,
                            const core::TargetPrediction& prediction,
                            const core::AimSolution& solution,
                            double processing_ms, double detection_ms,
                            bool simulated = false, bool rendered = false);
}  // namespace pure::ui
