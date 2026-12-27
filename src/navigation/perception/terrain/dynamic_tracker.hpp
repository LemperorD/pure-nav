#pragma once
#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <unordered_map>
#include <vector>

#include "data/nav_ds.hpp"

namespace pure::perception {
  /// @brief 动态航迹确认策略。
  enum class ConfirmationMode : std::uint8_t {
    kLegacy,   ///< 旧版两帧差分确认，用于复现早期静态误检基线。
    kCurrent,  ///< 当前三帧连续速度一致确认。
    kWindow    ///< 候选航迹窗口回归、净位移与方向一致性确认。
  };

  /// @brief 候选航迹确认窗口内的单次聚类观测。
  struct MotionObservation {
    core::Timestamp stamp_ns{0};                         ///< 观测时刻，ns。
    Eigen::Vector2d center_xy{Eigen::Vector2d::Zero()};  ///< 水平聚类质心，m。
    double radius_m{0};          ///< 聚类包围球半径，m。
    std::size_t point_count{0};  ///< 聚类点数。
  };

  /// @brief 候选航迹及其窗口运动证据缓存。
  struct TrackCandidate {
    std::deque<MotionObservation> observations;  ///< 按时间递增的观测序列。
    int consecutive_hits{0};                     ///< 连续关联成功次数。
    double displacement_m{0};                    ///< 净位移 D，m。
    double direction_consistency{0};  ///< 方向一致性 C=D/max(L,eps)。
    double regression_rms_m{0};       ///< 线性拟合残差 RMS，m。
  };

  /// @brief 滑窗运动证据评估结果。
  struct MotionEvidence {
    Eigen::Vector2d velocity_mps{
        Eigen::Vector2d::Zero()};     ///< 最小二乘 XY 速度，m/s。
    double duration_s{0};             ///< 观测首尾时间跨度，s。
    double displacement_m{0};         ///< 累计净位移 D，m。
    double path_length_m{0};          ///< 累计路径长度 L，m。
    double direction_consistency{0};  ///< 方向一致性 C=D/max(L,eps)。
    double regression_rms_m{0};       ///< 拟合残差 RMS，m。
    bool confirmed{false};            ///< 是否同时满足全部确认门限。
  };

  /// @brief 可选历史稳定静态体素支持率参数，用于消融静态轮廓假航迹。
  struct StaticSupportOptions {
    bool enabled{false};            ///< 是否启用静态体素支持率抑制。
    double resolution_m{0.10};      ///< 静态体素边长，m。
    int min_observation_frames{5};  ///< 体素成为稳定静态体素所需帧数。
    double min_duration_s{1.0};     ///< 稳定体素所需最短跨时，s。
    double support_ratio{0.85};     ///< 抑制新生航迹的支持率阈值。
    double local_radius_m{15.0};    ///< 参与背景统计的局部半径，m。
  };

  /// @brief 基于点云聚类的动态障碍跟踪参数。
  struct DynamicTrackerOptions {
    double cluster_resolution_m{0.25};  ///< 聚类栅格边长，m。
    double min_speed_mps{0.15};      ///< 水平速度低于该值按静态环境处理，m/s。
    double max_speed_mps{5.0};       ///< 水平单步速度上限，m/s。
    double association_gate_m{0.8};  ///< 航迹关联的最大质心距离，m。
    double measurement_noise_m{0.12};  ///< 质心量测噪声标准差，m。
    double process_noise_mps2{0.5};    ///< 加速度过程噪声标准差，m/s²。
    double prediction_valid_s{2.5};    ///< 最后一次观测后的预测期限，s。
    double max_coast_s{0.3};   ///< 航迹丢失后继续输出的短暂滑行时长，s。
    int max_lost_frames{12};   ///< 连续未关联帧数上限。
    int max_static_frames{3};  ///< 已确认航迹低于速度门限的保留帧数。
    int min_confirm_hits{3};   ///< 当前模式下新航迹确认所需连续一致次数。
    double max_object_radius_m{0.6};  ///< 聚类包围球半径上限，超过视为墙体。
    int min_cluster_points{3};        ///< 聚类最少点数，过滤远端墙面离散小簇。
    ConfirmationMode confirmation{
        ConfirmationMode::kCurrent};       ///< 航迹确认策略；缺省保持旧行为。
    double confirmation_window_s{0.8};     ///< 滑窗最长保留时间，s。
    int confirmation_min_hits{3};          ///< 滑窗确认最少观测帧数。
    double confirmation_min_span_s{0.18};  ///< 滑窗确认最短时间跨度，s。
    double confirmation_min_displacement_m{0.09};  ///< 最小净位移，m。
    double direction_consistency_min{0.75};        ///< 最小方向一致性。
    double regression_rms_max_m{0.06};             ///< 最大线性拟合残差，m。
    int max_candidate_count{256};                  ///< 候选航迹数量上限。
    int max_candidate_observations{16};            ///< 单候选保留观测上限。
    double max_frame_gap_s{0.5};          ///< 连续帧最大间隔，超过视为新流，s。
    StaticSupportOptions static_support;  ///< 静态体素支持率消融参数。
  };

  /// @brief 跟踪器诊断计数，供管线统计与实验归档。
  struct DynamicTrackerStats {
    std::uint64_t frames{0};                 ///< 已处理帧数。
    std::uint64_t candidates_created{0};     ///< 新建候选数。
    std::uint64_t candidates_confirmed{0};   ///< 候选转确认数。
    std::uint64_t candidates_suppressed{0};  ///< 静态支持率抑制数。
    std::uint64_t tracks_removed{0};         ///< 删除确认航迹数。
    std::uint64_t resets{0};                 ///< 流中断重置次数。
    std::size_t active_tracks{0};            ///< 当前确认航迹数。
    std::size_t active_candidates{0};        ///< 当前候选航迹数。
  };

  /**
   * @brief 评估候选航迹窗口内的 XY 运动证据。
   * @param[in] candidate 候选航迹观测序列；时间必须严格递增且有限。
   * @param[in] options 确认门限参数。
   * @return 速度、净位移、方向一致性、拟合残差与确认结论。
   * @note 非有限输入、时间回退或零时间跨度直接判为未确认。
   */
  MotionEvidence evaluateMotionEvidence(const TrackCandidate& candidate,
                                        const DynamicTrackerOptions& options);

  /**
   * @brief 配准点云的动态目标聚类、航迹关联与常速度卡尔曼跟踪器。
   * @note 过滤地面、车体及过大的静态聚类，只输出出现帧间运动的目标。
   *       静态结构由地形和占据地图层负责；不提供语义识别、遮挡重识别或
   *       多传感器融合。确认模式可通过配置选择旧版两帧、当前三帧或滑窗
   *       回归；候选航迹不输出给规划器，也不占用公开稳定 track_id。
   *       单实例由感知线程独占，定位会话切换时清空。
   */
  class DynamicTracker {
  public:
    /// @brief 保存参数；非法参数抛 invalid_argument。
    explicit DynamicTracker(DynamicTrackerOptions options = {});

    /**
     * @brief 跟踪全扫描，前景仅加速候选确认，不影响关联、滑行和静态抑制。
     * @param[in] input 同帧世界系点云和底盘状态。
     * @param[in] foreground 可选同帧原始点子集，仅在调用期间借用。
     * @return 已确认的带身份常速度目标。
     */
    std::vector<core::DynamicObstacle> update(
        const core::TerrainInput& input,
        const core::PointCloudMap* foreground = nullptr);

    /// @brief 清空航迹、候选与静态背景，保留参数。
    void reset();

    /// @brief 当前仍保留的确认航迹数量，供诊断和测试；不包含候选。
    std::size_t trackCount() const noexcept {
      return tracks_.size();
    }

    /// @brief 当前候选航迹数量；候选不会输出给规划器。
    std::size_t candidateCount() const noexcept {
      return candidates_.size();
    }

    /// @brief 返回累计诊断计数与当前活跃数量。
    const DynamicTrackerStats& stats() const noexcept {
      return stats_;
    }

  private:
    struct Track {
      std::uint64_t id{0};  ///< 会话内稳定的跟踪身份。
      Eigen::Matrix<double, 6, 1> state{
          Eigen::Matrix<double, 6, 1>::Zero()};  ///< [位置, 速度]，m、m/s。
      Eigen::Matrix<double, 6, 6> covariance{
          Eigen::Matrix<double, 6, 6>::Identity()};  ///< 状态误差协方差。
      double radius_m{0};                            ///< 最近观测包围球半径。
      int hits{0};                                   ///< 连续一致观测次数。
      int lost_frames{0};                            ///< 连续未关联次数。
      int still_frames{0};    ///< 低于速度门限的连续观测帧数。
      bool confirmed{false};  ///< 已通过连续观测确认。
      core::Vec3d confirm_velocity{
          core::Vec3d::Zero()};  ///< 确认序列中上一次速度估计，用于一致性比较。
      core::Timestamp state_stamp_ns{0};     ///< state 对应的预测时刻。
      core::Timestamp observed_stamp_ns{0};  ///< 最近真实观测时刻。
      core::DataHeader observed_header;      ///< 最近观测的消息身份。
      Eigen::Matrix<double, 6, 1> observed_state{
          Eigen::Matrix<double, 6, 1>::Zero()};  ///< 最近观测时刻的后验状态。
    };

    struct CandidateState {
      TrackCandidate candidate;                        ///< 窗口观测与证据字段。
      core::Vec3d last_position{core::Vec3d::Zero()};  ///< 最近三维质心。
      double radius_m{0};                              ///< 最近聚类半径。
      double static_support_ratio{0};                  ///< 最近静态体素支持率。
      bool moving_support{false};            ///< 最近关联的聚类有同帧遮挡证据。
      core::DataHeader observed_header;      ///< 最近观测消息身份。
      core::Timestamp observed_stamp_ns{0};  ///< 最近观测时刻。
    };

    struct Detection {
      bool moving_support{false};       ///< 至少三个不同点且占簇内点数两成。
      core::DynamicObstacle object;     ///< 聚类检测结果。
      std::vector<core::Vec3d> points;  ///< 聚类内有限三维点。
      double static_support_ratio{0};   ///< 历史稳定静态体素支持率。
    };

    struct VoxelKeyHash {
      std::size_t operator()(std::uint64_t key) const noexcept {
        key ^= key >> 33;
        key *= 0xff51afd7ed558ccdULL;
        key ^= key >> 33;
        return static_cast<std::size_t>(key);
      }
    };

    struct VoxelInfo {
      int frames{0};                      ///< 观测到的不同帧数。
      core::Timestamp first_stamp_ns{0};  ///< 首次观测时刻。
      core::Timestamp last_stamp_ns{0};   ///< 最近观测时刻。
    };

    static std::vector<Detection> cluster(const core::TerrainInput& input,
                                          const DynamicTrackerOptions& options,
                                          core::Timestamp valid_until_ns);
    /// @brief 只匹配当前扫描原点，避免邻近的墙面或不同高度的点共享证据。
    static void matchForeground(const core::PointCloudMap& scan,
                                const core::PointCloudMap& foreground,
                                std::vector<Detection>& detections);
    void predict(Track& track, core::Timestamp stamp_ns);
    void updateWithMeasurement(Track& track,
                               const core::DynamicObstacle& measurement,
                               core::Timestamp stamp_ns);
    std::vector<core::DynamicObstacle> output(core::Timestamp now) const;
    /// @brief 两次速度估计方向与大小是否一致，用于航迹确认的去抖。
    bool consistentVelocity(const core::Vec3d& a, const core::Vec3d& b) const;
    /// @brief 执行旧版/当前模式的逐帧差分与航迹更新。
    std::vector<core::DynamicObstacle> updateLegacyOrCurrent(
        const core::TerrainInput& input, const core::DataHeader& header,
        double dt, const std::vector<Detection>& detections,
        core::Timestamp valid_until_ns);
    /// @brief 执行滑窗候选状态机更新。
    std::vector<core::DynamicObstacle> updateWindow(
        const core::TerrainInput& input, const core::DataHeader& header,
        double dt, const std::vector<Detection>& detections,
        core::Timestamp valid_until_ns);
    /// @brief 计算每个检测聚类的历史稳定静态体素支持率。
    void computeStaticSupport(std::vector<Detection>& detections) const;
    /// @brief 查询历史后再把本帧点写入静态体素地图。
    void updateStaticVoxels(const core::TerrainInput& input);
    /// @brief 当前体素是否已达到稳定静态条件。
    bool isStableVoxel(const core::Vec3d& point) const;
    std::uint64_t voxelKey(const core::Vec3d& point) const;

    DynamicTrackerOptions options_;
    core::DataHeader previous_header_;
    std::vector<core::DynamicObstacle> previous_clusters_;
    std::vector<core::DynamicObstacle> last_output_;
    std::vector<Track> tracks_;
    std::vector<CandidateState> candidates_;
    std::unordered_map<std::uint64_t, VoxelInfo, VoxelKeyHash> static_voxels_;
    DynamicTrackerStats stats_;
    std::uint64_t next_track_id_{1};
  };
}  // namespace pure::perception
