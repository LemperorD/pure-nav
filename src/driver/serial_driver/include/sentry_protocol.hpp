#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "data/autoaim_ds.hpp"
#include "data/nav_ds.hpp"
#include "serial_driver.hpp"

namespace pure::driver {

  /// @brief 2027 哨兵电控串口协议常量（对应 Board 1 Protocol_UpperComputer v0.6
  /// / v5）。
  inline constexpr std::uint8_t kSentryFrameHeader1 = 0x42u;
  inline constexpr std::uint8_t kSentryFrameHeader2 = 0x52u;
  inline constexpr std::uint8_t kSentryProtocolVersion = 0x05u;
  inline constexpr std::uint8_t kSentryDownlinkDataSize = 72u;
  inline constexpr std::uint8_t kSentryUplinkDataSize = 238u;
  inline constexpr std::size_t kSentryDownlinkFrameSize =
      4u + kSentryDownlinkDataSize + 1u;  ///< 77 字节。
  inline constexpr std::size_t kSentryUplinkFrameSize =
      4u + kSentryUplinkDataSize + 1u;  ///< 243 字节。
  inline constexpr std::size_t kSentryReservedTelemetrySize = 138u;

  /// @brief 关节控制模式（AxisMode）；除 1/2 外的值电控按非法处理并置零力矩。
  enum class SentryAxisMode : std::uint8_t {
    kTorqueOnly = 1,     ///< 仅力矩：直接施加 *_torque。
    kTorquePlusPid = 2,  ///< 力矩 + 位置/速度内环。
  };

  /// @brief 下行底盘控制权指示（chassis_controllable）。
  enum class SentryChassisControl : std::uint8_t {
    kMcuLocked = 1,     ///< 电控锁底盘平移（允许小陀螺）。
    kUpperControl = 2,  ///< 交由上位机控制。
  };

  /// @brief 上行云台控制权反馈（gimbal_controllable）。
  enum class SentryGimbalControl : std::uint8_t {
    kMcuControl = 1,    ///< 全部电控/遥控器控制。
    kUpperControl = 2,  ///< 交由上位机控制。
  };

  /// @brief 下行变形控制位（deform_control / fold_control）。
  enum class SentryDeformControl : std::uint8_t {
    kNone = 0,    ///< 无动作。
    kFold = 1,    ///< 折叠/收拢。
    kUnfold = 2,  ///< 展开。
  };

#pragma pack(push, 1)
  /**
   * @brief 上位机 → MCU 下行协议帧（77 字节，小端，1 字节对齐）。
   * @note 底盘速度位于云台（大 Yaw）右手系 FLU：+x 前、+y 左、+yaw 逆时针。
   */
  struct SentrySendPacket {
    std::uint8_t frame_header1{kSentryFrameHeader1};
    std::uint8_t frame_header2{kSentryFrameHeader2};
    std::uint8_t protocol_version{kSentryProtocolVersion};
    std::uint8_t data_size{kSentryDownlinkDataSize};

    std::uint8_t friction_wheel_enable{0};
    std::uint8_t fire{0};
    std::uint8_t deform_control{0};
    std::uint8_t chassis_controllable{
        static_cast<std::uint8_t>(SentryChassisControl::kUpperControl)};

    float displacement_target_velocity_x{0.0f};
    float displacement_target_velocity_y{0.0f};
    float displacement_target_velocity_yaw{0.0f};

    std::uint8_t yaw_big_mode{
        static_cast<std::uint8_t>(SentryAxisMode::kTorquePlusPid)};
    double yaw_big_target_position{0.0};
    float yaw_big_target_velocity{0.0f};
    float yaw_big_torque{0.0f};

    std::uint8_t roll_mode{
        static_cast<std::uint8_t>(SentryAxisMode::kTorquePlusPid)};
    float roll_target_position{0.0f};
    float roll_target_velocity{0.0f};
    float roll_torque{0.0f};

    std::uint8_t yaw_small_mode{
        static_cast<std::uint8_t>(SentryAxisMode::kTorquePlusPid)};
    float yaw_small_target_position{0.0f};
    float yaw_small_target_velocity{0.0f};
    float yaw_small_torque{0.0f};

    std::uint8_t pitch_mode{
        static_cast<std::uint8_t>(SentryAxisMode::kTorquePlusPid)};
    float pitch_target_position{0.0f};
    float pitch_target_velocity{0.0f};
    float pitch_torque{0.0f};

    std::uint8_t crc8{0};
  };

  /**
   * @brief MCU → 上位机上行协议帧（243 字节，小端，1 字节对齐）。
   * @note 大 Yaw 与底盘 IMU 经 CAN2 转发更新率较低，帧间可能保持旧值。
   */
  struct SentryReceivePacket {
    std::uint8_t frame_header1{kSentryFrameHeader1};
    std::uint8_t frame_header2{kSentryFrameHeader2};
    std::uint8_t protocol_version{kSentryProtocolVersion};
    std::uint8_t data_size{kSentryUplinkDataSize};

    float bullet_velocity{0.0f};

    double yaw_big_position{0.0};
    float yaw_big_velocity{0.0f};
    float yaw_big_torque{0.0f};
    std::uint8_t yaw_big_temperature{0};

    float roll_position{0.0f};
    float roll_velocity{0.0f};
    float roll_torque{0.0f};
    std::uint8_t roll_temperature{0};

    float yaw_small_position{0.0f};
    float yaw_small_velocity{0.0f};
    float yaw_small_torque{0.0f};
    std::uint8_t yaw_small_temperature{0};

    float pitch_position{0.0f};
    float pitch_velocity{0.0f};
    float pitch_torque{0.0f};
    std::uint8_t pitch_temperature{0};

    float chassis_imu_yaw{0.0f};
    float chassis_imu_omega{0.0f};
    float chassis_imu_omega_x{0.0f};
    float chassis_imu_omega_y{0.0f};
    float chassis_imu_omega_z{0.0f};
    float chassis_imu_quaternion_w{1.0f};
    float chassis_imu_quaternion_x{0.0f};
    float chassis_imu_quaternion_y{0.0f};
    float chassis_imu_quaternion_z{0.0f};

    std::uint8_t mark{0};
    std::uint8_t color{0};
    std::uint8_t auto_aim_switch{0};
    std::uint8_t gimbal_controllable{
        static_cast<std::uint8_t>(SentryGimbalControl::kMcuControl)};

    std::array<std::uint8_t, kSentryReservedTelemetrySize> reserved_telemetry{};
    std::uint8_t crc8{0};
  };
#pragma pack(pop)

  static_assert(sizeof(SentrySendPacket) == kSentryDownlinkFrameSize,
                "SentrySendPacket size mismatch");
  static_assert(sizeof(SentryReceivePacket) == kSentryUplinkFrameSize,
                "SentryReceivePacket size mismatch");
  static_assert(offsetof(SentrySendPacket, chassis_controllable) == 7,
                "SentrySendPacket chassis_controllable offset mismatch");
  static_assert(offsetof(SentrySendPacket, displacement_target_velocity_x) == 8,
                "SentrySendPacket vx offset mismatch");
  static_assert(offsetof(SentrySendPacket, yaw_big_mode) == 20,
                "SentrySendPacket yaw_big_mode offset mismatch");
  static_assert(offsetof(SentrySendPacket, roll_mode) == 37,
                "SentrySendPacket roll_mode offset mismatch");
  static_assert(offsetof(SentrySendPacket, yaw_small_mode) == 50,
                "SentrySendPacket yaw_small_mode offset mismatch");
  static_assert(offsetof(SentrySendPacket, pitch_mode) == 63,
                "SentrySendPacket pitch_mode offset mismatch");
  static_assert(offsetof(SentrySendPacket, crc8) == 76,
                "SentrySendPacket crc8 offset mismatch");
  static_assert(offsetof(SentryReceivePacket, yaw_big_position) == 8,
                "SentryReceivePacket yaw_big_position offset mismatch");
  static_assert(offsetof(SentryReceivePacket, roll_position) == 25,
                "SentryReceivePacket roll_position offset mismatch");
  static_assert(offsetof(SentryReceivePacket, yaw_small_position) == 38,
                "SentryReceivePacket yaw_small_position offset mismatch");
  static_assert(offsetof(SentryReceivePacket, pitch_position) == 51,
                "SentryReceivePacket pitch_position offset mismatch");
  static_assert(offsetof(SentryReceivePacket, chassis_imu_yaw) == 64,
                "SentryReceivePacket chassis_imu_yaw offset mismatch");
  static_assert(offsetof(SentryReceivePacket, chassis_imu_quaternion_w) == 84,
                "SentryReceivePacket quat_w offset mismatch");
  static_assert(offsetof(SentryReceivePacket, mark) == 100,
                "SentryReceivePacket mark offset mismatch");
  static_assert(offsetof(SentryReceivePacket, gimbal_controllable) == 103,
                "SentryReceivePacket gimbal_controllable offset mismatch");
  static_assert(offsetof(SentryReceivePacket, reserved_telemetry) == 104,
                "SentryReceivePacket reserved_telemetry offset mismatch");
  static_assert(offsetof(SentryReceivePacket, crc8) == 242,
                "SentryReceivePacket crc8 offset mismatch");

  /**
   * @brief 上位机 FLU 坐标系与电控协议间的标定映射参数。
   * @note 协议约定上位机下发云台（大 Yaw）FLU 速度（+x 前、+y 左、+z 逆时针），
   *       Board 1 在 Total_AutoAim 取负一次、Board 2 在 Set_Chassis_Speed
   * 再取负 一次，净符号为 +1；Board 2 随后按 Angle_ChassisToCloud（顺时针为正）
   *       转到底盘 FRD 系。若底盘板仍使用 mm/s 与 vw/300 的旧量纲，可将
   *       linear_velocity_scale 设为 1000.0、yaw_rate_scale 设为 300.0。
   */
  struct SentryFrameCalibration {
    bool rotate_chassis_to_cloud{
        true};  ///< 是否将底盘系 FLU 速度旋转到大 Yaw 云台系 FLU。
    double linear_velocity_scale{
        1.0};  ///< 线速度缩放系数（协议 SI 为 1.0；若下板按 mm/s 解算则为
               ///< 1000.0）。
    double yaw_rate_scale{1.0};  ///< 角速度缩放系数（协议 SI 为 1.0；若下板除以
                                 ///< 300 则为 300.0）。
    double vx_sign{1.0};         ///< x 速度方向符号（+1 或 -1）。
    double vy_sign{1.0};         ///< y 速度方向符号（+1 或 -1）。
    double wz_sign{1.0};         ///< z 角速度方向符号（+1 或 -1）。

    double yaw_big_sign{1.0};  ///< 大 Yaw 电机正方向到 FLU 逆时针的符号。
    double yaw_big_zero_rad{
        0.0};  ///< 大 Yaw 对齐底盘 +X（前）时的电机读数，rad。
    double yaw_small_sign{1.0};      ///< 小 Yaw 电机正方向到 FLU 逆时针的符号。
    double yaw_small_zero_rad{0.0};  ///< 小 Yaw 零位偏置，rad。
    double pitch_sign{1.0};          ///< Pitch 电机正方向到右手系的符号。
    double pitch_zero_rad{0.0};      ///< Pitch 零位偏置，rad。
    double roll_sign{1.0};           ///< Roll 电机正方向到右手系的符号。
    double roll_zero_rad{0.0};       ///< Roll 零位偏置，rad。
  };

  /**
   * @brief 计算 DJI 裁判系统 CRC8（初值 0xFF，反射多项式 0x8C）。
   * @param[in] data 待校验字节指针，size > 0 时不可为空。
   * @param[in] size 字节数。
   * @return 计算得到的 CRC8 值。
   */
  std::uint8_t sentryCrc8(const std::uint8_t* data, std::size_t size) noexcept;

  /**
   * @brief 返回 DJI CRC8 的 256 项反射查表。
   * @return 固定长度查表常量引用，供独立向量测试逐字节核对。
   */
  const std::array<std::uint8_t, 256>& sentryCrc8Table() noexcept;

  /**
   * @brief 校验带末尾 CRC8 字节的完整协议帧。
   * @param[in] frame 完整帧字节指针（含末尾 CRC8）。
   * @param[in] size 整帧字节数，至少为 2。
   * @return 校验通过返回 true，否则返回 false。
   */
  bool verifySentryCrc8(const std::uint8_t* frame, std::size_t size) noexcept;

  /**
   * @brief 将下行包填充帧头、版本、长度与 CRC8，编码为 SerialMessage。
   * @param[in] packet 待发送的下行数据包（帧头与 CRC8 由本函数统一写入）。
   * @param[in] timestamp_ns 主机单调时钟提交时间，ns。
   * @return 可直接写入 /pure_nav_serial_tx 的 SerialMessage。
   */
  SerialMessage encodeSentryDownlink(const SentrySendPacket& packet,
                                     std::uint64_t timestamp_ns = 0) noexcept;

  /**
   * @brief 将 pure-nav 底盘 FLU 速度命令写入电控下行包。
   * @param[in] command 导航控制输出的底盘系 FLU 速度命令。
   * @param[in] now_ns 当前单调时钟时间，ns，用于检查命令是否过期。
   * @param[in] big_yaw_ccw_rad 当前大 Yaw 相对底盘的逆时针夹角，rad。
   * @param[in] calibration 坐标系符号、偏置与量纲标定。
   * @param[in,out] packet 目标下行包，仅更新底盘速度与控制权字段。
   * @param[in] chassis_control 底盘控制权标志，默认交由上位机控制。
   * @note 若 command 无效、过期、含非有限值或 chassis_control 为 kMcuLocked，
   *       平移速度清零；命令无效或过期时角速度亦清零。
   */
  void fillSentryChassisVelocity(
      const core::ChassisCommand& command, core::Timestamp now_ns,
      double big_yaw_ccw_rad, const SentryFrameCalibration& calibration,
      SentrySendPacket& packet,
      SentryChassisControl chassis_control =
          SentryChassisControl::kUpperControl) noexcept;

  /**
   * @brief 将上行包中的大 Yaw 电机读数换算为相对底盘的逆时针弧度（FLU）。
   * @param[in] packet MCU 上行反馈包。
   * @param[in] calibration 标定参数。
   * @return 逆时针为正的大 Yaw 夹角，rad。
   */
  double extractBigYawCcwRad(
      const SentryReceivePacket& packet,
      const SentryFrameCalibration& calibration) noexcept;

  /**
   * @brief 将 MCU 上行反馈包转换为 pure-nav 右手系云台状态。
   * @param[in] packet MCU 上行反馈包。
   * @param[in] header 时间戳、序号与参考系头信息。
   * @param[in] calibration 标定参数。
   * @return 组合大小 Yaw 后的 core::GimbalState。
   */
  core::GimbalState decodeSentryGimbalState(
      const SentryReceivePacket& packet, const core::DataHeader& header,
      const SentryFrameCalibration& calibration) noexcept;

  /**
   * @brief 将 pure-nav 自瞄解算结果写入下行包的小 Yaw / Pitch 与火控字段。
   * @param[in] solution 自瞄解算结果（右手系弧度/弧度每秒）。
   * @param[in] now_ns 当前单调时钟时间，ns。
   * @param[in] calibration 标定参数。
   * @param[in,out] packet 目标下行包。
   * @note 当 solution 无效或过期时关闭 fire，并保持关节为安全零力矩模式。
   */
  void fillSentryAimSolution(const core::AimSolution& solution,
                             core::Timestamp now_ns,
                             const SentryFrameCalibration& calibration,
                             SentrySendPacket& packet) noexcept;

  /**
   * @brief 面向 USB FS 分包流的 MCU 上行帧重组解析器。
   * @note 从连续字节流中同步 [0x42, 0x52, 0x05, 0xEE] 并校验 DJI CRC8，
   *       支持跨多个 64 字节 USB 包的帧拼接及假帧头重同步。
   */
  class SentryFrameParser {
  public:
    /**
     * @brief 喂入一段串口原始字节，提取所有合法上行帧。
     * @param[in] data 字节指针。
     * @param[in] size 字节数。
     * @param[out] packets 追加解析出的完整上行帧。
     * @return 本次新解析出的帧数。
     */
    std::size_t feed(const std::uint8_t* data, std::size_t size,
                     std::vector<SentryReceivePacket>& packets);

    /**
     * @brief 喂入一条 SerialMessage，提取所有合法上行帧。
     * @param[in] message 共享内存读取到的串口字节块。
     * @param[out] packets 追加解析出的完整上行帧。
     * @return 本次新解析出的帧数。
     */
    std::size_t feed(const SerialMessage& message,
                     std::vector<SentryReceivePacket>& packets);

    /// @brief 清空内部缓存与统计计数。
    void reset() noexcept;

    /// @brief 返回累计成功解码的帧数。
    std::uint64_t decodedFrames() const noexcept;

    /// @brief 返回累计 CRC8 校验失败次数。
    std::uint64_t crcErrors() const noexcept;

    /// @brief 返回当前缓冲区残留字节数。
    std::size_t bufferedBytes() const noexcept;

  private:
    std::vector<std::uint8_t> buffer_;
    std::uint64_t decoded_frames_{0};
    std::uint64_t crc_errors_{0};
  };

}  // namespace pure::driver
