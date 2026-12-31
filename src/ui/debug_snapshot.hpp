#pragma once

#include <filesystem>
#include <optional>
#include <string>

#include "data/nav_ds.hpp"

namespace pure::ui {
  /** @brief 具有实际变换来源的坐标系；pose 表达于导航参考系。 */
  struct DebugFrame {
    std::string name;   ///< ASCII 坐标系名。
    core::Pose3D pose;  ///< 相对快照参考系的完整刚体位姿，m。
  };
  /** @brief 模块运行结果事件，供 Web 与本地 RViz 日志栏实时展示。 */
  struct DebugEvent {
    std::int64_t timestamp_ms{0};  ///< Unix 毫秒时间戳。
    std::string level{"INFO"};     ///< 日志等级文本。
    std::string component;         ///< 所属模块名。
    std::string message;           ///< 操作执行结果说明。
  };

  /** @brief 可选导航调试层；占据快照只序列化至多 20000 个已占据体素。 */
  struct SnapshotExtras {
    std::shared_ptr<const core::GridMap3D> occupancy;  ///< 只读三维占据。
    core::NavigationGoal goal;                         ///< 已接收的导航任务。
    bool accepts_goals{false};            ///< 自主模式且启用信箱时为 true。
    std::string goal_status{"disabled"};  ///< ASCII 固定状态标识。
    std::shared_ptr<const core::GridMap2D> surface;  ///< 实际规划地形。
    core::PointCloudMap esdf;  ///< ROG-Map 水平切片，intensity 为有符号距离 m。
    std::vector<DebugFrame> frames;  ///< 已知变换，不伪造缺失坐标系。
    core::PointCloudMap scan{};      ///< 当前配准扫描，已抽样。
    std::vector<core::DynamicObstacle>
        dynamic_obstacles{};                  ///< 已确认的动态障碍物航迹。
    core::PointCloudMap m_detector_points{};  ///< M-Detector 运动前景点云。
    std::string dynamic_source{"cluster_tracker"};  ///< 动态障碍管线模式。
    double robot_length_m{0.62};                    ///< 车体包络长度，m。
    double robot_width_m{0.62};                     ///< 车体包络宽度，m。
    double robot_height_m{0.48};                    ///< 车体包络高度，m。
    std::vector<DebugEvent> events{};               ///< 近期模块运行结果事件。
    /**
     * @brief 仿真状态采样时刻映射到主机单调时钟的时间，单位 ns。
     * 未设置时按实车约定直接使用 state.header.stamp_ns。
     */
    std::optional<core::Timestamp> state_steady_ns{};
  };
  /**
   * @brief 原子发布版本 1 JSON 调试快照；失败抛异常且保留旧文件。
   * @param path 输出路径，父目录自动创建；每个路径只允许一个发布者。
   * @param state 定位状态，时间、会话等 64 位标识以字符串传输。
   * @param map 已抽样点云。
   * @param global_route 全局路径。
   * @param trajectory 局部轨迹。
   * @param extras 可选占据层和任务状态。
   * @note 仅用于观测，不构成控制接口；调用方负责限制频率和输入大小。
   */
  void writeDebugSnapshot(const std::filesystem::path& path,
                          const core::NavigationState& state,
                          const core::PointCloudMap& map,
                          const core::Trajectory& global_route,
                          const core::Trajectory& trajectory,
                          const SnapshotExtras& extras = {});
}  // namespace pure::ui
