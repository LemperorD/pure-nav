#pragma once

#include <filesystem>
#include "nav_common/runtime/navigation_backend.hpp"

namespace pure::app {
  struct LivoxInputConfig {
    std::filesystem::path driver_config;
    double scan_duration_ms{100};
    double min_range_m{0.5};
    double max_range_m{100};
    double max_imu_gap_ms{50};
    double max_packet_gap_ms{5};
    unsigned point_stride{3};
    // MID360 内置 IMU 与雷达轴平行；此适配器以 IMU 坐标系作为 base。
  };

  // 只负责 SLAM 输入，不提供自主导航/底盘输出。等待驱动先创建共享内存。
  NavigationBackendHandle makeLivoxInput(const LivoxInputConfig& config);
}  // namespace pure::app
