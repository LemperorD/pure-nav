#pragma once

#include <filesystem>

#include "data/nav_ds.hpp"

namespace pure::ui {
  /**
   * @brief 原子发布版本 1 JSON 调试快照；失败抛异常且保留旧文件。
   * @param path 输出路径，父目录自动创建；每个路径只允许一个发布者。
   * @param state 定位状态，时间、会话等 64 位标识以字符串传输。
   * @param map 已抽样点云。
   * @param global_route 全局路径。
   * @param trajectory 局部轨迹。
   * @note 仅用于观测，不构成控制接口；调用方负责限制频率和输入大小。
   */
  void writeDebugSnapshot(const std::filesystem::path& path,
                          const core::NavigationState& state,
                          const core::PointCloudMap& map,
                          const core::Trajectory& global_route,
                          const core::Trajectory& trajectory);
}  // namespace pure::ui
