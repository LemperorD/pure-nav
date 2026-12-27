#pragma once
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <vector>

#include "factory/navigation_factory.hpp"
#include "perception/terrain/dynamic_tracker.hpp"

namespace pure::perception {
  /// @brief 动态前景分割模式；各模式共用同一份完整配准扫描。
  enum class MotionSegmentationMode : std::uint8_t {
    kNone,       ///< 直接对完整配准点云聚类跟踪。
    kMDetector,  ///< 先运行 M-detector 遮挡分割，再聚类跟踪运动点。
    kHybrid,     ///< 跟踪全扫描聚类，同帧遮挡证据可加速运动确认。
  };

  /// @brief 动态障碍感知管线的组合配置。
  struct DynamicPipelineOptions {
    MotionSegmentationMode segmentation{
        MotionSegmentationMode::kNone};  ///< 可选 M-detector 分割。
    DynamicTrackerOptions tracker;       ///< 聚类跟踪与确认参数。
    std::filesystem::path
        m_detector_config;  ///< M-detector 配置路径，空用默认。
  };

  /// @brief 管线累计诊断计数；用于回放统计和运行诊断。
  struct PipelineStats {
    std::uint64_t frames{0};                    ///< 调用 update 的总帧数。
    std::uint64_t valid_frames{0};              ///< 完整且进入跟踪的帧数。
    std::uint64_t incomplete_frames{0};         ///< 扫描不完整或帧不匹配帧数。
    std::uint64_t duplicate_frames{0};          ///< 重复扫描序号帧数。
    std::uint64_t out_of_order_frames{0};       ///< 时间/序号回退帧数。
    std::uint64_t reset_frames{0};              ///< 会话切换或流中断重置次数。
    std::uint64_t empty_scans{0};               ///< 完整但为空的扫描帧数。
    std::uint64_t m_detector_input_points{0};   ///< M-detector 输入点数。
    std::uint64_t m_detector_output_points{0};  ///< M-detector 输出点数。
    std::uint64_t output_obstacles{0};          ///< 累计输出障碍条数。
    std::uint64_t candidates_created{0};        ///< 累计候选创建数。
    std::uint64_t candidates_confirmed{0};      ///< 累计候选确认数。
    std::uint64_t candidates_suppressed{0};     ///< 累计静态支持抑制数。
    std::uint64_t tracks_removed{0};            ///< 累计删除确认航迹数。
    std::size_t active_tracks{0};               ///< 当前确认航迹数。
    std::size_t active_candidates{0};           ///< 当前候选航迹数。
  };

  /**
   * @brief 统一封装可选 M-detector 与 DynamicTracker 的动态障碍感知管线。
   * @note 单线程独占；候选航迹不会出现在 update 返回值中。缺失/不完整扫描
   *       保留上次输出，重复扫描直接忽略，会话切换或流中断重置算法历史。
   */
  class DynamicPipeline {
  public:
    /// @brief 保存配置并校验参数；非法参数抛 invalid_argument。
    explicit DynamicPipeline(const DynamicPipelineOptions& options = {});

    /**
     * @brief 输入同帧配准扫描，返回已确认的动态障碍航迹。
     * @param[in] input 含扫描、底盘状态和雷达位姿的感知输入。
     * @return 已确认航迹；空扫描、缺失或重复输入按类注释处理。
     */
    std::vector<core::DynamicObstacle> update(const core::TerrainInput& input);

    /// @brief 清空跟踪器与分割历史，保留累计统计。
    void reset();

    /**
     * @brief 最近一次有效扫描的 M-detector 前景，坐标系与原扫描相同。
     * @return 借用至下一次 update 或 reset。未启用分割或重置后为空。
     * @note 重复或不完整输入保留前一帧。有效但未检出时返回带帧头的空云。
     */
    const core::PointCloudMap& lastMovingPoints() const noexcept {
      return last_moving_points_;
    }

    /// @brief 读取累计诊断统计。
    const PipelineStats& stats() const noexcept {
      return stats_;
    }

    /// @brief 读取内部分割模式与配置。
    const DynamicPipelineOptions& options() const noexcept {
      return options_;
    }

  private:
    /// @brief 清空算法内部状态但不清零累计统计。
    void resetInternal();

    DynamicPipelineOptions options_;
    std::unique_ptr<DynamicTracker> tracker_;
    std::unique_ptr<core::IMotionSegmentation> segmentation_;
    std::vector<core::DynamicObstacle> last_output_;
    PipelineStats stats_;
    bool has_previous_{false};
    std::uint64_t previous_sequence_{0};
    std::uint64_t previous_session_{0};
    std::uint64_t previous_state_session_{0};
    core::Frame previous_frame_{core::Frame::kMap};
    core::Timestamp previous_stamp_ns_{0};
    core::PointCloudMap last_moving_points_;
  };

  /**
   * @brief 从动态跟踪配置文件加载参数。
   * @param[in] path YAML 配置文件路径，必须存在且 version 为 1。
   * @return 解析并校验后的参数；缺失字段使用代码默认值。
   * @throws std::invalid_argument 配置键未知、类型错误或参数越界。
   */
  DynamicTrackerOptions loadDynamicTrackerOptions(
      const std::filesystem::path& path);
}  // namespace pure::perception
