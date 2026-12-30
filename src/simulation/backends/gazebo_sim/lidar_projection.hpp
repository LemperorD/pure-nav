#pragma once
#ifdef PURE_NAV_HAS_GAZEBO_SIM
#include <gz/msgs/laserscan.pb.h>

#include <deque>
#include <optional>

#include "data/nav_ds.hpp"
#include "simulation/common/mid360_scan_pattern.hpp"

namespace pure::simulation {
  /**
   * @brief 保存物理雷达的 Map 位姿，供异步 GPU 扫描按采样时间配准。
   * @note 仅仿真线程使用；保留最近 2 s、最多 8192 步，时间回退清空历史。
   */
  class LidarPoseHistory {
  public:
    /// @brief 记录仿真时间（s）与雷达世界位姿；同一时刻覆盖。
    void record(double time_s, const core::Pose3D& pose);
    /// @brief 平移线性插值、姿态 slerp；不外推，缺少时间覆盖时返回空。
    std::optional<core::Pose3D> at(double time_s) const;

  private:
    struct Sample {
      double time_s;
      core::Pose3D pose;
    };
    std::deque<Sample> samples_;
  };

  /**
   * @brief 将 LaserScan 的雷达局部球坐标转换成 Map 点云。
   * @param[in] scan 原生扫描；不采用消息的 world_pose 作为完整 TF。
   * @param[in] map_from_lidar 扫描时刻从物理雷达坐标系到 Map 的完整位姿。
   * @param[in] header 应用层采样身份，必须为 Map。
   * @return 无效扫描返回 incomplete；有效回波执行 p_map = t + R * p_lidar。
   */
  core::PointCloudMap projectLidarScan(const gz::msgs::LaserScan& scan,
                                       const core::Pose3D& map_from_lidar,
                                       const core::DataHeader& header);

  /**
   * @brief 在 GPU 球面深度图上按 Livox Mid-360 非重复花瓣轨迹采样并投影到 Map。
   * @param[in] scan Gazebo GPU 球面深度扫描。
   * @param[in] map_from_lidar 扫描时刻雷达在 Map 系下的位姿。
   * @param[in] header 应用层采样身份，必须为 Map。
   * @param[in] source_time_s 仿真采样时刻（s），用于跨帧推进非重复棱镜相位。
   * @param[in] config Mid-360 非重复扫描参数。
   * @return 完整非重复扫描点云；连续表面采用保边 1/r 双线性插值，深度跳变处
   *         退回最近有效栅格，不产生前景-背景飞点。
   */
  core::PointCloudMap projectLidarScanNonRepetitive(
      const gz::msgs::LaserScan& scan, const core::Pose3D& map_from_lidar,
      const core::DataHeader& header, double source_time_s,
      const Mid360ScanConfig& config = {});

  /**
   * @brief 在 GPU 球面深度图上按 Livox Mid-360
   * 非重复花瓣轨迹提取局部系原始扫描。
   * @param[in] scan Gazebo GPU 球面深度扫描。
   * @param[in] header 应用层采样身份；输出 frame 固定为 kLidar。
   * @param[in] source_time_s 仿真采样时刻（s），用于跨帧推进非重复棱镜相位。
   * @param[in] config Mid-360 非重复扫描参数。
   * @return 雷达局部坐标系非重复扫描；非法扫描返回 incomplete。
   */
  core::PointCloudMap extractRawLidarScanNonRepetitive(
      const gz::msgs::LaserScan& scan, const core::DataHeader& header,
      double source_time_s, const Mid360ScanConfig& config = {});
}  // namespace pure::simulation
#endif
