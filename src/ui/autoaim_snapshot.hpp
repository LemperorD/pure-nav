#pragma once
#include <filesystem>

#include "data/autoaim_ds.hpp"

namespace pure::ui {
  /// @brief 仅仿真使用的真值诊断信息；不进入设备或算法输入。
  struct AutoAimSimulationTruth {
    core::Vec3d target_position{core::Vec3d::Zero()};  ///< 目标真值位置，m。
    core::ImagePoint target_image_point{};  ///< 目标真值在当前相机中的像素。
    bool target_image_valid{false};         ///< 像素点是否在相机前方且有效。
    double angular_error_rad{-1};           ///< 当前云台相对真值的角误差。
    double time_s{-1};                      ///< 仿真时间，s。
  };
  /// @brief 真实渲染视觉管线诊断；不参与检测算法输入。
  struct AutoAimDiagnostics {
    std::string vision_source{"synthetic"};  ///< rendered / synthetic。
    std::string detector;                    ///< 配置的检测器名称。
    std::string enemy_team;                  ///< red / blue。
    bool camera_available{false};            ///< 最近一步是否收到有效相机帧。
    std::uint64_t received_frames{0};        ///< 新序列相机帧计数。
    std::uint64_t duplicate_frames{0};       ///< 重复序列相机帧计数。
    std::uint64_t stale_frames{0};           ///< 过期/缺失帧计数。
    std::uint64_t rejected_frames{0};        ///< 格式或时间拒收帧计数。
    double brightness_p99{0.0};              ///< 图像亮度 99 分位 [0,255]。
    double brightness_std{0.0};              ///< 图像灰度标准差 [0,255]。
    std::uint64_t low_brightness_frames{0};  ///< 连续低亮度帧计数。
    bool low_brightness_warning{false};      ///< 连续 30 帧 P99 < 8 告警。
    bool startup_timeout{false};             ///< 首帧墙钟超时标志。
    std::string last_error;                  ///< 最近一次拒收/检测错误。
  };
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
   * @param truth 可选的仿真真值诊断；为空时不写入 oracle 字段。
   * @param diagnostics 可选的视觉管线防黑屏诊断；为空时不写入诊断字段。
   * @note 调用者将发布频率限制至 20 Hz；失败抛异常并保留旧快照。
   */
  void writeAutoAimSnapshot(const std::filesystem::path& path,
                            const core::AutoAimInput& input,
                            const core::DetectionFrame& detections,
                            const core::TargetPrediction& prediction,
                            const core::AimSolution& solution,
                            double processing_ms, double detection_ms,
                            bool simulated = false, bool rendered = false,
                            const AutoAimSimulationTruth* truth = nullptr,
                            const AutoAimDiagnostics* diagnostics = nullptr);
}  // namespace pure::ui
