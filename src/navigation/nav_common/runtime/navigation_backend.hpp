#pragma once

#include <filesystem>
#include <functional>
#include <memory>

#include "factory/navigation_factory.hpp"

namespace pure::app {
  /// @brief 雷达与 IMU 的刚性安装位置。
  enum class LidarMount { kChassis, kGimbal };

  /**
   * @brief 定位时刻的底盘到 LIO 跟踪 IMU 的变换及相对运动。
   * @note 按请求时间采样或插值；姿态须归一化，时间采用单调时钟 ns。
   */
  struct TrackingFromBase {
    core::Pose3D pose;  ///< 底盘在 IMU 系中的位姿，位置单位 m。
    core::Vec3d linear_velocity{
        core::Vec3d::Zero()};  ///< IMU 系中的相对线速度，m/s。
    core::Vec3d angular_velocity{
        core::Vec3d::Zero()};  ///< IMU 系中的底盘相对角速度，rad/s。
    core::Timestamp stamp_ns{0},
        valid_until_ns{0};  ///< 采样时间和有效期限，ns。
  };

  /// @brief 自主导航的算法实例与设备标定回调，各阶段独占自己的可变状态。
  struct AutonomousModules {
    std::unique_ptr<core::ITerrain> terrain;     ///< 配准后的地形分析。
    std::unique_ptr<core::IPlan> planner;        ///< 全局规划独立实例。
    std::unique_ptr<core::IPlan> local_planner;  ///< 局部规划独立实例。
    std::unique_ptr<core::IControl> controller;  ///< 周期控制独立实例。
    std::function<core::LocalizationInput(const core::LocalizationInput&)>
        preprocess;  ///< 可选预处理，保留扫描身份和惯性历史。
    std::function<core::NavigationGoal(const core::NavigationState&)>
        decide;  ///< 从位姿生成或刷新任务。
    std::function<core::TerrainInput(const core::LocalizationInput&,
                                     const core::NavigationState&)>
        register_scan;  ///< 同帧去畸变和坐标变换。
    std::function<TrackingFromBase(core::Timestamp, LidarMount)>
        tracking_from_base;  ///< 显式安装配置下自主模式必需，由定位线程调用。
    std::function<std::vector<core::DynamicObstacle>(const core::TerrainInput&)>
        track_obstacles;  ///< 可选动态跟踪器；同帧世界系位置、速度与预测期限。
    core::RobotCapability robot;  ///< 已标定的车体通行能力。
  };

  /// @brief 后端取帧结果；暂时无数据与输入结束必须明确区分。
  enum class NavigationInputStatus { kWaiting, kScan, kFinished };

  /// @brief 导航设备适配表，不要求后端继承应用层基类。
  /// @note next 在 50ms 内返回；所有回调可能并发执行，使用同一单调时钟。
  struct NavigationBackend {
    AutonomousModules modules;  ///< 装配时移动给运行状态，不在工作线程中修改。
    std::function<NavigationInputStatus(core::LocalizationInput&)>
        next;  ///< 同步输入。
    std::function<void(const core::ChassisCommand&)>
        publish;  ///< 有界底盘输出。
  };

  using CreateNavigationBackend = NavigationBackend* (*)(const char*);
  using DestroyNavigationBackend = void (*)(NavigationBackend*);
  /// @brief 可选 pure_nav_read_chassis_motion 导出，由控制线程非阻塞调用。
  /// @note 仅在写入新请求时返回 true；后端负责同步多线程读写。
  using ReadChassisMotion = bool (*)(NavigationBackend*, core::ChassisMotion*);
  using NavigationBackendHandle =
      std::unique_ptr<NavigationBackend,
                      std::function<void(NavigationBackend*)>>;

  /// @brief 载入后端并绑定销毁逻辑，后端释放后才卸载动态库。
  /// @param library_path 导出 pure_nav_create_backend/destroy_backend
  /// 的动态库。
  /// @param config_path 交给后端读取的导航配置。
  /// @param[out] read_chassis_motion 可选模式读取函数，未导出时置空；
  /// 只能在返回的后端句柄存活时调用。
  /// @return 持有设备适配表和动态库生命周期的句柄。
  /// @note 后端需使用相同编译器/C++ ABI 重编译；销毁函数不得抛异常。
  NavigationBackendHandle loadNavigationBackend(
      const std::filesystem::path& library_path,
      const std::filesystem::path& config_path,
      ReadChassisMotion* read_chassis_motion = nullptr);

}  // namespace pure::app
