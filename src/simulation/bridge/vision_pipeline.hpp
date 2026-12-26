#pragma once
#include <filesystem>
#include <memory>
#include <string>

#include "data/autoaim_ds.hpp"

namespace pure::simulation {
  /// @brief 真实视觉仿真管线选项，对应 config/simulation/vision_rendered.yaml。
  struct VisionOptions {
    std::string source{"rendered"};  ///< rendered 或 synthetic。
    std::string detector{
        "armor_network"};         ///< armor_network 或 color_detector。
    std::string mode{"vehicle"};  ///< vehicle/outpost/rune_small/rune_large。
    std::string enemy_team{"blue"};                 ///< red 或 blue。
    std::string vehicle_tracker{"vehicle_ekf"};     ///< 车辆/前哨跟踪算法名。
    std::string rune_detector{"rune_onnxruntime"};  ///< 独立符检测算法名。
    bool publish_raw_image{true};          ///< 无检测时仍发布原始相机图像。
    bool publish_overlay{true};            ///< 允许发布检测叠加诊断。
    double max_frame_age_ms{150.0};        ///< 允许的最大相机帧年龄，ms。
    double startup_timeout_s{10.0};        ///< 首帧等待墙钟超时，s。
    bool allow_synthetic_fallback{false};  ///< 禁止静默合成降级。
  };

  /// @brief 单帧真实视觉处理结果，包含检测、预测与选中模式目标状态。
  struct VisionResult {
    core::DetectionFrame detections;       ///< 装甲板检测（过滤后）。
    core::DetectionFrame rune_detections;  ///< 符检测原始结果。
    core::TargetPrediction prediction;     ///< 选中模式的预测序列。
    core::TargetState target;              ///< 选中模式的跟踪状态。
    bool detections_valid{false};          ///< 装甲板检测是否成功执行。
    bool rune_valid{false};                ///< 符检测是否成功执行。
    std::string last_error;                ///< 最近一次检测错误。
  };

  /// @brief 将配置字符串映射为 AutoAimMode；非法名称抛 invalid_argument。
  core::AutoAimMode parseVisionMode(const std::string& mode);

  /// @brief 校验并返回视觉管线选项；非法值抛 invalid_argument。
  VisionOptions validateVisionOptions(VisionOptions options);

  /**
   * @brief 真实视觉闭环：armor_v8/color_detector + ParallelPredictors。
   * @note 只消费输入图像与已同步观察者状态，不使用任何目标真值；实例由
   *       仿真线程独占，process 不可重入。检测失败返回空结果并记录错误，
   *       不生成合成目标图像。
   */
  class VisionPipeline {
  public:
    /// @brief 默认构造，须先调用 init 才能 process。
    VisionPipeline();
    /// @brief 保存选项，尚未初始化模型。
    explicit VisionPipeline(VisionOptions options);
    ~VisionPipeline();
    VisionPipeline(const VisionPipeline&) = delete;
    VisionPipeline& operator=(const VisionPipeline&) = delete;
    /// @brief 用构造时选项初始化真实模型与四路预测器。
    void init();
    /// @brief 重新校验选项并初始化真实模型与四路预测器。
    void init(const VisionOptions& options);
    /**
     * @brief 处理一帧输入并返回检测与跟踪结果。
     * @param[in] input 同帧图像、相机内参、观察者与云台同步状态。
     * @param[in] control_stamp_ns 控制时刻，单位 ns 单调时间。
     * @return 选中模式的检测、预测和目标状态；无检测不视为执行失败。
     * @throws std::logic_error 未初始化时调用。
     */
    VisionResult process(const core::AutoAimInput& input,
                         core::Timestamp control_stamp_ns);
    /// @brief 清空预测器/检测器状态；已初始化时重新初始化模型。
    void reset();
    /// @brief 当前选项只读引用。
    const VisionOptions& options() const noexcept;

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
  };
}  // namespace pure::simulation
