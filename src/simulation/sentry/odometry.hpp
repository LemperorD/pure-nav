#pragma once
#include <mujoco/mujoco.h>

#include "factory/navigation_factory.hpp"
#include "nav_common/runtime/navigation_recorder.hpp"

namespace pure::simulation::sentry {
  /// @brief 同一仿真时钟下的虚拟惯导与 Point-LIO。IMU 和射线原点共址于云台。
  class Odometry {
  public:
    /// @brief 指定录像导出期间的调试录包目录。空路径不录制。
    void record(const std::filesystem::path& directory);
    /// @brief 等待调试包写入完成，丢帧或写入失败时抛异常。
    void finish();
    /// @brief 初始化估计器。只在复位时用已知出生位姿做地图对齐。
    void reset(const mjModel* model, mjData* data, int site);
    /// @brief 存入每个 2 ms 区间的比力和角速度，按积分右端标时。
    void sample(const mjData* data);
    /// @brief 处理同一时刻的雷达局部点，返回最新 IMU 位姿。
    core::NavigationState update(std::vector<core::LidarPoint> hits);

  private:
    std::unique_ptr<core::INavigationProduct> product_;
    std::unique_ptr<app::NavigationRecorder> recorder_;
    core::Timestamp epoch_{};
    core::LocalizationInput input_;
    std::uint64_t sequence_{};
  };
}  // namespace pure::simulation::sentry
