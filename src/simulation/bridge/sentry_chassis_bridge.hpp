#pragma once

#include <cstdint>

#include "data/nav_ds.hpp"
#include "sentry_protocol.hpp"

namespace pure::simulation {
  /**
   * @brief 虚拟下位机解码后的底盘 FLU 速度指令及协议诊断。
   */
  struct DecodedSentryChassisCommand {
    core::Vec3d linear{core::Vec3d::Zero()};   ///< 底盘 FLU 线速度，m/s。
    core::Vec3d angular{core::Vec3d::Zero()};  ///< 底盘 FLU 角速度，rad/s。
    bool valid{false};                         ///< 协议帧合法且命令有效。
    bool crc_ok{false};  ///< 77 字节下行帧 CRC8 校验通过。
    driver::SentryChassisControl chassis_control{
        driver::SentryChassisControl::kUpperControl};  ///< 下行底盘控制权标志。
  };

  /**
   * @brief 仿真与 2027 哨兵电控协议一致的虚拟下位机桥接器。
   * @note 完整执行 ChassisCommand(底盘 FLU) -> fillSentryChassisVelocity(大 Yaw
   * 云台 FLU) -> encodeSentryDownlink(77B+CRC8) -> 虚拟下位机字节解码 +
   * 逆旋转回 底盘 FLU，确保小陀螺/常规导航切换与实车电控链路完全一致。
   */
  class SentryChassisBridge {
  public:
    /**
     * @brief 构造桥接器。
     * @param[in] calibration 上位机与电控协议间的坐标系及量纲标定。
     */
    explicit SentryChassisBridge(
        driver::SentryFrameCalibration calibration = {}) noexcept;

    /**
     * @brief 编码并经虚拟下位机解码单步底盘控制指令。
     * @param[in] command 导航控制输出的底盘系 FLU 速度命令。
     * @param[in] now_ns 当前单调时间，ns。
     * @param[in] big_yaw_ccw_rad 当前大 Yaw 相对底盘的逆时针夹角，rad。
     * @param[in] chassis_control 底盘控制权标志。
     * @return 解码后的底盘 FLU 速度与校验状态；无效或损坏帧返回零速。
     */
    DecodedSentryChassisCommand roundTrip(
        const core::ChassisCommand& command, core::Timestamp now_ns,
        double big_yaw_ccw_rad,
        driver::SentryChassisControl chassis_control =
            driver::SentryChassisControl::kUpperControl) noexcept;

    /**
     * @brief 直接从原始 77 字节下行帧解码底盘 FLU 速度（供协议/损坏帧单测）。
     * @param[in] wire 编码后的串口下行消息。
     * @param[in] big_yaw_ccw_rad 当前大 Yaw 相对底盘的逆时针夹角，rad。
     * @return 解码结果；任意字段非法或 CRC 错误均输出零速。
     */
    DecodedSentryChassisCommand decodeDownlink(
        const driver::SerialMessage& wire, double big_yaw_ccw_rad) noexcept;

    /// @brief 累计成功处理的下行帧数。
    std::uint64_t frames() const noexcept {
      return frames_;
    }

    /// @brief 累计协议头/长度/CRC 错误次数。
    std::uint64_t crcErrors() const noexcept {
      return crc_errors_;
    }

  private:
    driver::SentryFrameCalibration calibration_{};
    std::uint64_t frames_{0};
    std::uint64_t crc_errors_{0};
  };
}  // namespace pure::simulation
