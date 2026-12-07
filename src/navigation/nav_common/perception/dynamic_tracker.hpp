#pragma once
#include "data/nav_ds.hpp"

namespace pure::perception {
  /**
   * @brief 配准点云的保守平面聚类/最近邻速度跟踪器，供地面车辆默认后端使用。
   * @note 过滤地面和车体；仅对可关联的小型聚类输出常速度预测。
   *       不具备遮挡重识别或语义检测能力；设备可通过 track_obstacles 替换。
   *       单实例由感知线程独占，定位会话切换时清空。
   */
  class DynamicTracker {
  public:
    /// @brief 输入同帧世界系点云和底盘状态，返回带误差余量的动态包围球。
    std::vector<core::DynamicObstacle> update(const core::TerrainInput& input);

  private:
    core::DataHeader previous_header_;
    std::vector<core::DynamicObstacle> previous_;
    std::vector<core::DynamicObstacle> moving_;
  };
}  // namespace pure::perception
