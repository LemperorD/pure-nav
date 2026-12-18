#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <vector>

#include "data/nav_ds.hpp"
#include "recording/auto_recorder.hpp"

namespace pure::app {
  struct NavigationDebugSnapshot;

  /**
   * @brief 将导航进程和仿真共用的状态、控制、规划与传感器数据写入 MCAP。
   * @note
   * - 只注册主题并转发到 AutoRecorder；自动开始/停止由其中根据车速决定；
   * - 点云、地图和 ESDF 只在录制已开始后序列化，避免静止空闲时复制大数组；
   * - 状态、命令、事件、目标和轨迹摘要会进入开始前的内存预录；
   * - 类本身线程安全，允许输入、控制与调试快照线程并发调用。
   */
  class NavigationRecorder {
  public:
    /// @brief 按给定触发参数创建录制器；目录为空时禁用。
    explicit NavigationRecorder(common::recording::Options options);
    ~NavigationRecorder();
    NavigationRecorder(const NavigationRecorder&) = delete;
    NavigationRecorder& operator=(const NavigationRecorder&) = delete;

    /// @brief 当前配置是否启用了目录输出。
    bool enabled() const;
    /// @brief 当前是否正在写 MCAP 文件。
    bool recording() const;
    /// @brief 返回底层录制器状态。
    common::recording::Status status() const;
    /// @brief 返回已完成的 MCAP 文件。
    std::vector<std::filesystem::path> files() const;
    /// @brief 刷新异步写入队列并完成当前文件。
    void close();
    /// @brief 等待已提交数据写入完成，不关闭当前文件。
    void flush();

    /// @brief 记录定位状态、速度姿态，并用水平速度驱动自动开始/停止。
    void recordState(const core::NavigationState& state);
    /// @brief 记录底盘命令。
    void recordCommand(const core::ChassisCommand& command);
    /// @brief 记录一次原始扫描与随帧惯性测量序列。
    void recordInput(const core::LocalizationInput& input);
    /// @brief 记录当前导航任务。
    void recordGoal(const core::NavigationGoal& goal);
    /// @brief 记录地形摘要、动态障碍物和地形点云。
    void recordTerrain(const core::TerrainMap& terrain,
                       const core::NavigationState& state);
    /// @brief 记录全局路线或局部轨迹及对应点云。
    /// @param[in] trajectory 规划结果。
    /// @param[in] global true 为全局路线，false 为局部轨迹。
    void recordTrajectory(const core::Trajectory& trajectory, bool global);
    /// @brief 记录单帧点云；仅录制期间序列化。
    void recordScan(const core::PointCloudMap& scan);
    /// @brief 记录调试地图点云；仅录制期间序列化。
    void recordMap(const core::PointCloudMap& map);
    /// @brief 记录调试快照中的状态、地图、路线和地形等可用数据。
    void recordSnapshot(const NavigationDebugSnapshot& snapshot);
    /**
     * @brief 记录一条导航事件，并可触发自动开始录制。
     * @param[in] stamp_ns 事件时间，ns。
     * @param[in] type 简短事件类别。
     * @param[in] detail 补充说明，可为空。
     * @param[in] trigger true 表示重要事件，可开始或延长录制。
     */
    void recordEvent(std::int64_t stamp_ns, std::string_view type,
                     std::string_view detail, bool trigger = true);

  private:
    enum class Topic {
      kState,
      kCommand,
      kEvent,
      kGoal,
      kGlobalRoute,
      kLocalTrajectory,
      kTerrain,
      kObstacles,
      kPose,
      kImu,
      kGlobalPoints,
      kLocalPoints,
      kScan,
      kMap,
      kSurface,
      kEsdf,
      kCount
    };

    bool allow(Topic topic, std::int64_t stamp_ns, std::int64_t interval_ns);
    void submitState(const core::NavigationState& state);
    void submitPose(const core::NavigationState& state);
    void recordPointTopic(Topic topic, std::uint16_t channel,
                          const core::PointCloudMap& cloud,
                          const std::string& frame, std::int64_t stamp_ns,
                          std::size_t max_points);
    void recordSurface(const core::GridMap2D& surface, std::int64_t stamp_ns);
    void recordObstacles(const std::vector<core::DynamicObstacle>& obstacles,
                         const core::DataHeader& header);
    void recordImu(const std::vector<core::ImuSample>& samples);
    void submit(std::uint16_t channel, std::int64_t stamp_ns,
                std::string payload);
    std::int64_t wallFromStamp(std::int64_t stamp_ns) const;
    std::int64_t eventStamp(std::int64_t stamp_ns) const;

    common::recording::Options options_;
    common::recording::AutoRecorder auto_recorder_;
    std::uint16_t state_channel_{0};
    std::uint16_t command_channel_{0};
    std::uint16_t event_channel_{0};
    std::uint16_t goal_channel_{0};
    std::uint16_t global_route_channel_{0};
    std::uint16_t local_trajectory_channel_{0};
    std::uint16_t terrain_channel_{0};
    std::uint16_t obstacles_channel_{0};
    std::uint16_t pose_channel_{0};
    std::uint16_t imu_channel_{0};
    std::uint16_t global_points_channel_{0};
    std::uint16_t local_points_channel_{0};
    std::uint16_t scan_channel_{0};
    std::uint16_t map_channel_{0};
    std::uint16_t surface_channel_{0};
    std::uint16_t esdf_channel_{0};

    mutable std::mutex state_mutex_;
    std::array<std::int64_t, static_cast<std::size_t>(Topic::kCount)>
        last_emit_ns_{};
    std::int64_t last_state_stamp_{0};
    core::LocalizationState previous_localization_{
        core::LocalizationState::kInitializing};
    bool has_previous_localization_{false};
    std::uint64_t previous_session_{0};
    std::int64_t wall_offset_ns_{0};
  };
}  // namespace pure::app
