#pragma once

#include <cstddef>
#include <cstdint>

#include "data/nav_ds.hpp"

namespace pure::simulation {
  /**
   * @brief Livox Mid-360 非重复花瓣/螺旋扫描参数。
   * @note 默认视场角与真实 Mid-360 一致：水平 360°、俯仰 [-7°, +52°]。
   *       通过两路不可通约旋转频率叠加棱镜进动相位，使单帧呈连续花瓣扫描线，
   *       连续帧在角空间互补加密而不重复同一批机械水平扫描环。
   */
  struct Mid360ScanConfig {
    double min_elevation_rad{-0.12217304764};  ///< 最小俯仰角，默认 -7° (rad)。
    double max_elevation_rad{0.90757121104};  ///< 最大俯仰角，默认 +52° (rad)。
    double frame_duration_s{0.1};             ///< 单帧扫描时间窗，默认 0.1 s。
    std::size_t samples_per_frame{
        20000};  ///< 单帧发射射线数（10 Hz 对应 200k pts/s）。
    double azimuth_freq_hz{373.29};  ///< 方位主扫描频率 (Hz)。
    double elevation_freq_hz{
        289.17};                   ///< 俯仰调制频率 (Hz)，与方位频率不可通约。
    double prism_freq_hz{19.73};   ///< 棱镜慢进动频率 (Hz)。
    double azimuth_mod_rad{0.25};  ///< 棱镜对方位角的周期相位调制幅值 (rad)。
    double elevation_phase_mod_rad{0.85};  ///< 棱镜对俯仰相位的进动幅值 (rad)。
  };

  /**
   * @brief 单条 Mid-360 非重复扫描射线的球坐标方向与帧内时间偏移。
   */
  struct Mid360Ray {
    double azimuth_rad{0.0};  ///< 方位角，归一化到 [0, 2*pi)，rad。
    double elevation_rad{
        0.0};  ///< 俯仰角，位于 [min_elevation_rad, max_elevation_rad]，rad。
    std::uint32_t offset_ns{0};  ///< 相对帧起始时刻的帧内时间偏移，ns。
  };

  /**
   * @brief 计算指定帧起始时间与序号对应的 Mid-360 非重复扫描射线。
   * @param[in] frame_start_s 帧起始仿真时间，单位秒，用于跨帧连续推进棱镜相位。
   * @param[in] index 帧内射线索引，范围 [0, config.samples_per_frame)。
   * @param[in] config Mid-360 非重复扫描参数。
   * @return 雷达局部坐标系下的球坐标射线与帧内时间偏移。
   */
  Mid360Ray sampleMid360Ray(double frame_start_s, std::size_t index,
                            const Mid360ScanConfig& config = {});

  /**
   * @brief 将 Mid-360 球坐标射线转为雷达局部坐标系单位方向向量。
   * @param[in] ray 球坐标射线（+X 为前、+Y 为左、+Z 为上）。
   * @return 单位长度方向向量。
   */
  core::Vec3d mid360RayDirection(const Mid360Ray& ray) noexcept;
}  // namespace pure::simulation
