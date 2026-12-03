#pragma once
#include <filesystem>

#include "data/autoaim_ds.hpp"

namespace pure::ui {
  // 有界诊断输出，调用者限制至 20 Hz；包含与检测同帧的有界 JPEG 图像。
  void writeAutoAimSnapshot(const std::filesystem::path& path,
                            const core::AutoAimInput& input,
                            const core::DetectionFrame& detections,
                            const core::TargetPrediction& prediction,
                            const core::AimSolution& solution,
                            double processing_ms, double detection_ms,
                            bool simulated = false);
}  // namespace pure::ui
