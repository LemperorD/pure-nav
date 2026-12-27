#pragma once

#include <optional>

#include "IMU_Processing.hpp"
#include "ikd-Tree/ikd_Tree.h"

namespace fastlio {

  /** @brief 按时间组帧。点云和 IMU 须使用同一时基，所有操作在同一线程执行。 */
  class Synchronizer {
  public:
    /** @brief 按时间递增放入不可变样本。无效或回退时间抛出
     * std::invalid_argument。 */
    void pushImu(FastLioImu::ConstPtr sample);
    /**
     * @brief 接管一帧预处理点云，等待 IMU 覆盖帧末。
     * @param[in] begin 首点绝对时间，秒。
     * @param[in] cloud 调用后不可再修改其点数据。
     * @param[in] end 可选真实帧末秒数，抽稀时应在丢弃尾点之前取得。
     * @throws std::invalid_argument 空帧、时间回退或偏移越界。
     */
    void pushScan(double begin, PointCloudXYZI::Ptr cloud,
                  std::optional<double> end = {});
    /** @brief 取出最早的完整同步包，缺少帧末 IMU 时返回 false 且保留数据。 */
    bool sync_packages(MeasureGroup& packet);

  private:
    std::deque<MeasureGroup> scans_;
    std::deque<FastLioImu::ConstPtr> samples_;
    std::optional<double> last_scan_end_;
    std::optional<double> last_sample_time_;
  };

  /** @brief 学习版建图参数。默认值用于离线演示，未作实车标定。 */
  struct MappingConfig {
    double scan_leaf = 0.2;       ///< 帧内体素边长，米。
    double map_leaf = 0.2;        ///< 地图体素边长，米。
    double cube_length = 200;     ///< 局部地图边长，米，须大于三倍探测距离。
    double detection_range = 30;  ///< 触发滑窗移动的参考距离，米。
    double variance = 0.001;      ///< 单个点面距离的方差，平方米。
    int iterations = 4;           ///< 传给 IKFoM 的迭代上限参数。
    bool estimate_extrinsics = true;  ///< 是否计算外参对应的六列雅可比。
  };

  /** @brief 一帧处理结果，区分纯预测与具有地图约束的更新。 */
  enum class FrameStatus {
    Initializing,  ///< 静止样本用于初始化。
    MapBuilt,      ///< 首批世界系点已建树。
    Predicted,     ///< 观测不足，仅保留 IMU 预测。
    Updated        ///< 已使用点面观测修正。
  };

  /**
   * @brief 一条轨迹的滤波器和局部地图。各实例独立，同一实例须串行使用。
   * @note 析构时自动等待 ikd-Tree 重建线程退出。
   */
  class LaserMapping {
  public:
    /** @brief 检查参数并绑定预测与观测回调，非法参数抛出
     * std::invalid_argument。 */
    explicit LaserMapping(MappingConfig config = {});
    /** @brief 消费按时间排序的同步包，输入约束见 ImuProcess::Process。 */
    FrameStatus process(const MeasureGroup& packet);
    /** @brief 初始化前配置雷达到 IMU 的外参和噪声。 */
    ImuProcess& imu() {
      return imu_;
    }
    /** @brief 借用当前滤波器，状态、协方差随下一帧改变。 */
    const Filter& filter() const {
      return filter_;
    }
    /** @brief 借用帧末雷达系下的去畸变点云。 */
    const PointCloudXYZI& cloud() const {
      return *cloud_;
    }
    /** @brief 最近一帧最后一次观测回调的有效残差行数。 */
    std::size_t matches() const {
      return matches_;
    }

  private:
    /** @brief 计算 N 个点面残差和 N×12 的直接观测雅可比。 */
    static void h_share_model(state_ikfom& state,
                              esekfom::dyn_share_datastruct<double>& data);
    /** @brief 按雷达世界位置滑动局部地图并删除退出窗口的区域。 */
    void lasermap_fov_segment(const V3D& lidar_position);
    /** @brief 按更新后的位姿插入地图，避免当前帧参与自身匹配。 */
    void map_incremental();
    static thread_local LaserMapping* active_;
    MappingConfig config_;
    Filter filter_;
    ImuProcess imu_;
    std::unique_ptr<KD_TREE<PointType>> tree_;
    std::optional<BoxPointType> bounds_;
    PointCloudXYZI::Ptr cloud_{new PointCloudXYZI};
    PointCloudXYZI downsampled_;
    std::vector<PointVector> nearest_;
    std::size_t matches_ = 0;
  };
}  // namespace fastlio
