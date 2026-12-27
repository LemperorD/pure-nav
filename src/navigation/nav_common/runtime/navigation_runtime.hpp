#pragma once
#include <filesystem>
#include <functional>
#include <limits>
#include <mutex>
#include <string>
#include <vector>

#include "nav_common/decision/goal_command.hpp"
#include "nav_common/runtime/livox_input.hpp"
#include "nav_common/runtime/navigation_backend.hpp"
#include "perception/terrain/dynamic_pipeline.hpp"
#include "perception/terrain/dynamic_tracker.hpp"
#include "recording/auto_recorder.hpp"

namespace pure::app {
  /// @brief 整车坐标反馈来源；旧配置缺省保持 backend 行为。
  enum class FrameSource : std::uint8_t {
    kBackend,   ///< 由外部设备后端提供 tracking_from_base。
    kSentryV5,  ///< 真实串口 v5 上行反馈。
    kSimMcu,    ///< 仿真 SimMcu 统一电控反馈。
  };

  /// @brief 有界调试快照；坐标系和时间分别保留在各消息头中。
  struct NavigationDebugSnapshot {
    core::NavigationState state;                       ///< 最新定位。
    std::shared_ptr<const core::GridMap3D> occupancy;  ///< 三维占据快照。
    std::shared_ptr<const core::GridMap2D> surface;    ///< 当前规划地形。
    core::PointCloudMap esdf;                          ///< ROG-Map 切片。
    core::NavigationGoal goal;            ///< 当前任务，包含 Web 接收回执。
    bool accepts_goals{false};            ///< 当前进程允许接收 Web 任务。
    std::string goal_status{"disabled"};  ///< Web 信箱处理结果。
    core::PointCloudMap map;              ///< 抽样后的地图，最多 20000 点。
    core::PointCloudMap scan;             ///< 当前配准扫描，最多 20000 点。
    core::DataStatus terrain_status{core::DataStatus::kUnavailable};
    std::vector<core::DynamicObstacle> dynamic_obstacles;  ///< 当前跟踪目标。
    core::PointCloudMap m_detector_points;  ///< M-Detector 运动前景点云。
    std::string dynamic_source{"cluster_tracker"};  ///< 动态障碍管线模式。
    core::Trajectory global_route;  ///< 最多 2000 个全局路径点。
    core::Trajectory trajectory;    ///< 最多 2000 个局部轨迹点。
  };

  /// @brief 导航进程的模式、模块选择、文件路径与应用调度频率。
  struct NavigationConfig {
    std::filesystem::path debug_snapshot;  ///< 可选原子 JSON 输出路径。
    bool explicit_mount{
        false};  ///< 是否显式配置安装位置；旧后端直接返回底盘状态。
    LidarMount lidar_mount{LidarMount::kChassis};  ///< 雷达安装位置。
    std::filesystem::path vehicle_file;            ///< 可选整车标定 YAML 路径。
    FrameSource frame_source{FrameSource::kBackend};  ///< 坐标反馈来源。
    bool web_goals{false};                   ///< 自主模式允许 Web 覆盖任务。
    bool occupancy_mapping{true};            ///< 启用 ROG-Map 局部占据建图。
    bool mapping{true};                      ///< 启用建图及退出保存。
    bool autonomous{false};                  ///< 启用自主决策、规划和控制。
    std::string slam_algorithm{"superlio"};  ///< 定位与建图算法名。
    std::string planner_algorithm{"grid_esdf_ego"};  ///< 两级规划使用的算法名。
    std::string controller_algorithm{"omni_pid"};    ///< 控制算法名。
    bool use_m_detector{false};  ///< 跟踪前启用 M-detector 遮挡分割。
    perception::MotionSegmentationMode dynamic_segmentation{
        perception::MotionSegmentationMode::kNone};  ///< 动态障碍分割模式。
    perception::DynamicTrackerOptions
        dynamic_tracker_options;  ///< 聚类跟踪器参数，来自进程配置。
    std::filesystem::path m_detector_config;  ///< 可选 M-detector 配置路径。
    std::filesystem::path prior_map;          ///< 可选先验，自主模式必填。
    std::filesystem::path output_map;         ///< 建图输出，禁止覆盖先验。
    std::filesystem::path backend;            ///< 设备适配动态库路径。
    bool use_livox{false};                    ///< 内置实时 SLAM 输入。
    LivoxInputConfig livox;
    std::vector<std::filesystem::path>
        scans;                             ///< 离线扫描文件，不与实时输入混用。
    double decision_hz{10};                ///< 决策目标频率，Hz。
    double global_planning_hz{5};          ///< 全局规划目标频率，Hz。
    double local_planning_hz{50};          ///< 局部规划目标频率，Hz。
    common::recording::Options recording;  ///< 自动录包配置；目录为空关闭。
  };

  /// @brief 校验导航配置，将文件路径解析为相对配置文件的绝对路径。
  /// @param path 进程配置文件。
  NavigationConfig loadNavigationConfig(const std::filesystem::path& path);

  /// @brief 读取已完成的三维先验地图快照。
  /// @param path XYZ 或 XYZI 文本地图。
  core::PointCloudMap readMap(const std::filesystem::path& path);

  /// @brief 校验地图后原子替换目标文件，失败时保留旧地图。
  /// @param path 输出文件路径。
  /// @param map 完整且至少包含五个有效点的地图。
  void writeMap(const std::filesystem::path& path,
                const core::PointCloudMap& map);

  /// @brief 读取一帧扫描和对应惯性测量历史，拒绝截断或重复记录。
  /// @param path 离线扫描文本文件。
  core::LocalizationInput readScan(const std::filesystem::path& path);

  /// @brief 持有导航算法实例和共享快照，保证异步结果不会覆盖更新的上下文。
  /// @note 每个阶段只有一个调用线程，不同阶段允许并发；保存地图须等待线程退出。
  class NavigationRuntime {
  public:
    /// @brief 在装配线程初始化算法，检查模式、地图与自主模块是否完整。
    /// @param config 已校验的进程配置。
    /// @param slam 用于创建定位算法的工厂。
    /// @param modules 自主算法实例和标定回调，所有权转交运行状态。
    NavigationRuntime(NavigationConfig config,
                      const core::INavigationFactory& slam,
                      AutonomousModules modules = {});

    /// @brief 顺序执行各阶段，供离线调试使用；不能与分阶段调用混用。
    /// @param input 完整同步扫描。
    void process(const core::LocalizationInput& input);

    /// @brief 更新位姿及可选地图，并在失定位时使下游快照失效。
    /// @param input 时间递增的扫描和惯性测量历史。
    core::NavigationState localize(const core::LocalizationInput& input);

    /// @brief 执行可选原始预处理，不依赖定位，禁止改变扫描身份与时间。
    /// @param input 与定位线程共享的只读原始帧。
    core::LocalizationInput preprocess(const core::LocalizationInput& input);

    /// @brief 将同帧预处理结果与位姿汇合，配准后生成地形快照。
    /// @param input 原始或预处理后的扫描。
    /// @param state 该扫描对应的位姿，不能用最近位姿替代。
    void perceive(const core::LocalizationInput& input,
                  const core::NavigationState& state);

    /// @brief 从最新位姿刷新任务，任务变更时清空旧规划结果。
    void decide();

    /// @brief 在独立全局规划实例上更新可复用的几何路线。
    void planGlobal();

    /// @brief 在独立局部规划实例上用最新地形复核路线并更新轨迹。
    void planLocal();

    /// @brief 检查输入有效性后计算底盘命令，无效时返回无效零速。
    /// @param now 与传感器处于同一单调时钟域的时间，ns。
    /// @param dt 距上次控制的时间，s，必须有限且为正。
    core::ChassisCommand control(core::Timestamp now, double dt);

    /// @brief 线程安全地设置下一控制快照的航向策略，可在同一任务内反复调用。
    /// @param motion 合法的运动模式和有符号角速度，执行时受车体能力限制。
    /// @return 自主导航接受请求时为 true，其他情况保留原请求。
    bool setChassisMotion(core::ChassisMotion motion);

    /// @brief 线程安全地读取最近接受的航向策略。
    core::ChassisMotion chassisMotion() const;

    /// @brief 返回控制模块设定的目标频率，Hz；未启用时为零。
    double controllerFrequency() const noexcept;

    /// @brief 返回应用线程数量，含协调线程，不计算法内部线程。
    std::size_t workerCount() const noexcept;

    /// @brief 在快照锁内获取有界副本，允许与算法线程并发调用。
    NavigationDebugSnapshot debugSnapshot() const;

    /// @brief 返回 ROG-Map 三维占据快照；尚无可信观测或失定位时为空。
    std::shared_ptr<const core::GridMap3D> occupancySnapshot() const;

    /// @brief 所有工作线程退出后保存最新地图，导航模式不写文件。
    void saveMap() const;

  private:
    /// @brief 在已持有快照锁时构造一致的规划输入并检查任务有效性。
    bool planningInput(core::PlanningInput& input) const;

    perception::DynamicPipeline dynamic_pipeline_;
    GoalMailbox goal_mailbox_;
    std::string goal_status_{"idle"};
    NavigationConfig config_;
    std::unique_ptr<core::ISlam> slam_;
    AutonomousModules modules_;
    core::PointCloudMap map_;
    core::PointCloudMap debug_scan_;
    core::PointCloudMap debug_m_detector_points_;
    std::unique_ptr<core::IOccupancyMap> occupancy_mapper_;
    std::shared_ptr<const core::GridMap3D> occupancy_;
    std::shared_ptr<const core::GridMap2D>
        surface_;               ///< 仅地形更新时复制，调试线程共享。
    core::PointCloudMap esdf_;  ///< 与占据图同源的距离切片。
    std::uint64_t perception_epoch_{0};

    mutable std::mutex snapshot_mutex_;
    core::NavigationState state_;
    core::TerrainMap terrain_;
    core::NavigationGoal goal_;
    core::Trajectory global_route_;
    core::Trajectory trajectory_;
    core::ChassisMotion chassis_motion_;

    core::Timestamp perception_floor_{
        std::numeric_limits<core::Timestamp>::min()};
    std::uint64_t state_epoch_{0};
    std::uint64_t goal_epoch_{0};
    std::uint64_t terrain_epoch_{0};
  };

}  // namespace pure::app
