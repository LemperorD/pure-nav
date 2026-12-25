#pragma once
#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "data/nav_ds.hpp"

namespace pure::perception {
  /// @brief 基于点云聚类的动态障碍跟踪参数。
  struct DynamicTrackerOptions {
    double cluster_resolution_m{0.25};  ///< 聚类栅格边长，m。
    double min_speed_mps{0.15};         ///< 低于该速度按静态环境处理，m/s。
    double max_speed_mps{5.0};          ///< 单步速度上限，m/s。
    double association_gate_m{0.8};     ///< 航迹关联的最大质心距离，m。
    double measurement_noise_m{0.12};   ///< 质心量测噪声标准差，m。
    double process_noise_mps2{0.5};     ///< 加速度过程噪声标准差，m/s²。
    double prediction_valid_s{2.5};     ///< 最后一次观测后的预测期限，s。
    double max_coast_s{0.3};   ///< 航迹丢失后继续输出的短暂滑行时长，s。
    int max_lost_frames{12};   ///< 连续未关联帧数上限。
    int max_static_frames{3};  ///< 已确认航迹低于速度门限的保留帧数。
    int min_confirm_hits{3};   ///< 新航迹确认所需的最小连续一致观测次数。
    double max_object_radius_m{0.6};  ///< 聚类包围球半径上限，超过视为墙体。
  };

  /**
   * @brief 配准点云的动态目标聚类、航迹关联与常速度卡尔曼跟踪器。
   * @note 过滤地面、车体及过大的静态聚类，只输出出现帧间运动的目标。
   *       静态结构由地形和占据地图层负责；不提供语义识别、遮挡重识别或
   *       多传感器融合。单实例由感知线程独占，定位会话切换时清空。
   */
  class DynamicTracker {
  public:
    /// @brief 保存参数；非法参数抛 invalid_argument。
    explicit DynamicTracker(DynamicTrackerOptions options = {});

    /// @brief 输入同帧世界系点云和底盘状态，返回带身份的常速度目标。
    std::vector<core::DynamicObstacle> update(const core::TerrainInput& input);

    /// @brief 当前仍保留的航迹数量，供诊断和测试；不包含静态聚类。
    std::size_t trackCount() const noexcept {
      return tracks_.size();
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

    void predict(Track& track, core::Timestamp stamp_ns);
    void updateWithMeasurement(Track& track,
                               const core::DynamicObstacle& measurement,
                               core::Timestamp stamp_ns);
    std::vector<core::DynamicObstacle> output(core::Timestamp now) const;
    /// @brief 两次速度估计方向与大小是否一致，用于航迹确认的去抖。
    bool consistentVelocity(const core::Vec3d& a, const core::Vec3d& b) const;

    DynamicTrackerOptions options_;
    core::DataHeader previous_header_;
    std::vector<core::DynamicObstacle> previous_clusters_;
    std::vector<core::DynamicObstacle> last_output_;
    std::vector<Track> tracks_;
    std::uint64_t next_track_id_{1};
  };
}  // namespace pure::perception
