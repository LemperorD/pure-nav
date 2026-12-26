#include "simulation/bridge/sim_mcu.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>

namespace pure::simulation {
  namespace {
    constexpr double kPi = 3.14159265358979323846;

    bool finiteJoint(const common::JointSample& sample) noexcept {
      return std::isfinite(sample.position_rad)
          && std::isfinite(sample.velocity_radps);
    }
  }  // namespace

  SimMcu::SimMcu(SimMcuConfig config)
      : config_(std::move(config)), rng_(config_.seed) {
    if (!std::isfinite(config_.feedback_rate_hz)
        || config_.feedback_rate_hz <= 0.0
        || config_.feedback_rate_hz > 10000.0) {
      throw std::invalid_argument("invalid SimMcu feedback_rate_hz");
    }
    if (!std::isfinite(config_.delay_ms) || config_.delay_ms < 0.0
        || !std::isfinite(config_.jitter_ms) || config_.jitter_ms < 0.0
        || !std::isfinite(config_.drop_probability)
        || config_.drop_probability < 0.0 || config_.drop_probability > 1.0
        || !std::isfinite(config_.reorder_probability)
        || config_.reorder_probability < 0.0
        || config_.reorder_probability > 1.0
        || !std::isfinite(config_.yaw_big_zero_bias_deg)) {
      throw std::invalid_argument("invalid SimMcu channel parameters");
    }
    if (config_.profile != "si_contract"
        && config_.profile != "firmware_snapshot") {
      throw std::invalid_argument(
          "SimMcu profile must be si_contract or firmware_snapshot");
    }
  }

  driver::SentryReceivePacket SimMcu::buildPacket(const JointReadback& joints,
                                                  const ImuReadback& imu) {
    driver::SentryReceivePacket packet{};
    packet.bullet_velocity = 27.0f;

    const double bias = config_.yaw_big_zero_bias_deg * kPi / 180.0;
    packet.yaw_big_position = static_cast<double>(joints.yaw_big.position_rad)
                            + bias;
    packet.yaw_big_velocity = static_cast<float>(joints.yaw_big.velocity_radps);
    packet.yaw_big_torque = 0.0f;
    packet.yaw_big_temperature = 30;

    // 双轴模型显式声明 roll / yaw_small 固定为 0，禁止伪造读数。
    const common::JointSample roll = config_.four_axis
                                       ? joints.roll
                                       : common::JointSample{0.0, 0.0};
    const common::JointSample small = config_.four_axis
                                        ? joints.yaw_small
                                        : common::JointSample{0.0, 0.0};
    packet.roll_position = static_cast<float>(roll.position_rad);
    packet.roll_velocity = static_cast<float>(roll.velocity_radps);
    packet.roll_torque = 0.0f;
    packet.roll_temperature = 30;
    packet.yaw_small_position = static_cast<float>(small.position_rad);
    packet.yaw_small_velocity = static_cast<float>(small.velocity_radps);
    packet.yaw_small_torque = 0.0f;
    packet.yaw_small_temperature = 30;

    packet.pitch_position = static_cast<float>(joints.pitch.position_rad);
    packet.pitch_velocity = static_cast<float>(joints.pitch.velocity_radps);
    packet.pitch_torque = 0.0f;
    packet.pitch_temperature = 30;

    const auto& orientation = imu.orientation;
    packet.chassis_imu_quaternion_w = static_cast<float>(orientation.w());
    packet.chassis_imu_quaternion_x = static_cast<float>(orientation.x());
    packet.chassis_imu_quaternion_y = static_cast<float>(orientation.y());
    packet.chassis_imu_quaternion_z = static_cast<float>(orientation.z());
    double imu_yaw = 0.0;
    if (orientation.coeffs().allFinite() && orientation.norm() > 1e-6) {
      const Eigen::Quaterniond normalized = orientation.normalized();
      imu_yaw = std::atan2(2.0
                               * (normalized.w() * normalized.z()
                                  + normalized.x() * normalized.y()),
                           1.0
                               - 2.0
                                     * (normalized.y() * normalized.y()
                                        + normalized.z() * normalized.z()));
    }
    packet.chassis_imu_yaw = static_cast<float>(imu_yaw);
    packet.chassis_imu_omega_z = static_cast<float>(imu.angular_velocity.z());
    packet.chassis_imu_omega = packet.chassis_imu_omega_z;
    packet.chassis_imu_omega_x = static_cast<float>(imu.angular_velocity.x());
    packet.chassis_imu_omega_y = static_cast<float>(imu.angular_velocity.y());

    packet.mark = mark_++;
    packet.color = 1;
    packet.auto_aim_switch = 0;
    packet.gimbal_controllable = static_cast<std::uint8_t>(
        driver::SentryGimbalControl::kMcuControl);
    // reserved_telemetry 保留默认零值，不借用保留区伪造时间戳。
    return packet;
  }

  void SimMcu::observe(const JointReadback& joints,
                       const ImuReadback& chassis_imu,
                       std::int64_t simulation_ns) {
    if (!finiteJoint(joints.yaw_big) || !finiteJoint(joints.roll)
        || !finiteJoint(joints.yaw_small) || !finiteJoint(joints.pitch)
        || !chassis_imu.orientation.coeffs().allFinite()
        || !chassis_imu.angular_velocity.allFinite()) {
      throw std::invalid_argument("SimMcu observation must be finite");
    }
    latest_joints_ = joints;
    latest_imu_ = chassis_imu;
    now_ns_ = simulation_ns;
    const std::int64_t period_ns = static_cast<std::int64_t>(
        std::llround(1e9 / config_.feedback_rate_hz));
    if (!has_observation_) {
      has_observation_ = true;
      next_emit_ns_ = simulation_ns;
    }
    if (!connected_) {
      return;
    }
    int emitted = 0;
    while (simulation_ns >= next_emit_ns_ && emitted < 1000) {
      const std::int64_t sample_ns = next_emit_ns_;
      const auto packet = buildPacket(latest_joints_, latest_imu_);
      ++stats_.uplink_frames;
      next_emit_ns_ += period_ns;
      ++emitted;
      std::uniform_real_distribution<double> unit(0.0, 1.0);
      if (unit(rng_) < config_.drop_probability) {
        ++stats_.dropped_frames;
        continue;
      }
      std::uniform_real_distribution<double> jitter(-1.0, 1.0);
      const double delay_ns = config_.delay_ms * 1e6
                            + jitter(rng_) * config_.jitter_ms * 1e6;
      std::int64_t deliver_ns = sample_ns
                              + static_cast<std::int64_t>(
                                    std::max(0.0, std::round(delay_ns)));
      if (unit(rng_) < config_.reorder_probability) {
        deliver_ns += 2 * period_ns;
        ++stats_.reordered_frames;
      }
      const auto message = driver::encodeSentryUplink(
          packet, static_cast<std::uint64_t>(deliver_ns));
      pending_.push_back(Pending{deliver_ns, sample_ns, order_++, message});
    }
  }

  std::optional<driver::SerialMessage> SimMcu::nextUplink() {
    if (pending_.empty()) {
      return std::nullopt;
    }
    auto best = pending_.end();
    for (auto it = pending_.begin(); it != pending_.end(); ++it) {
      if (it->deliver_ns > now_ns_) {
        continue;
      }
      if (best == pending_.end() || it->deliver_ns < best->deliver_ns
          || (it->deliver_ns == best->deliver_ns && it->order < best->order)) {
        best = it;
      }
    }
    if (best == pending_.end()) {
      return std::nullopt;
    }
    const auto result = best->message;
    last_uplink_sample_ns_ = best->sample_ns;
    pending_.erase(best);
    ++stats_.delivered_frames;
    return result;
  }

  DecodedSimMcuCommand SimMcu::decodeDownlink(
      const driver::SentrySendPacket& packet, std::int64_t now_ns) const {
    (void)now_ns;
    DecodedSimMcuCommand command;
    command.crc_ok = true;
    const double requested_vx = static_cast<double>(
        packet.displacement_target_velocity_x);
    const double requested_vy = static_cast<double>(
        packet.displacement_target_velocity_y);
    const double requested_yaw = static_cast<double>(
        packet.displacement_target_velocity_yaw);
    const bool locked = packet.chassis_controllable
                     == static_cast<std::uint8_t>(
                            driver::SentryChassisControl::kMcuLocked);

    // Board 1 TDF.c::Total_AutoAim()：平移受 controllable 锁约束，yaw
    // 不受锁影响。
    command.board1_x_velocity = locked ? 0.0 : -requested_vx;
    command.board1_y_velocity = locked ? 0.0 : -requested_vy;
    command.board1_z_rotation = -requested_yaw;

    const double theta = latest_joints_.yaw_big.position_rad;
    const double c = std::cos(theta);
    const double s = std::sin(theta);

    if (config_.profile == "si_contract") {
      // 标准 SI 契约：Board1 与 Board2 各取负一次抵消，Board2 按顺时针
      // 大 Yaw 角旋转回底盘 FRD，再换算到底盘 FLU。
      double vx_cloud = -command.board1_x_velocity;
      double vy_cloud = -command.board1_y_velocity;
      const double wz_cloud = -command.board1_z_rotation;
      if (!std::isfinite(theta)) {
        vx_cloud = 0.0;
        vy_cloud = 0.0;
      }
      command.linear = {c * vx_cloud - s * vy_cloud,
                        s * vx_cloud + c * vy_cloud, 0.0};
      command.yaw_rate_rps = wz_cloud;
      command.board1_auto_aim_flag = true;
      command.board1_total_or_partial_flag = true;
      command.board2_full_auto_branch = true;
      command.fallback_branch_used = false;
      command.linear_scale_applied = 1.0;
      command.yaw_rate_scale_applied = 1.0;
      command.valid = true;
      return command;
    }

    // firmware_snapshot：Board1 的 0x11F 未置 AutoAimFlag(bit1) 与
    // Total_Or_Partial_Flag(bit4)，因此 Board2 的 upper_com_ctrl_flag=0，
    // 全自动分支（big_yaw_coordinate_* 恒为 0）不可达。
    command.board1_auto_aim_flag = false;
    command.board1_total_or_partial_flag = false;
    command.board2_full_auto_branch = false;
    command.tdf_online = config_.tdf_online;
    command.full_auto_coordinate_zero = true;
    // Board 2 全自动分支只读取 big_yaw_coordinate_vx/vy/vz，而这三个变量在
    // 当前底盘工程中未发现活动赋值路径，因而恒为 0；由于 0x11F 缺标志，
    // 实际固件不会进入该分支，但这里显式保留其零速断点用于回归。
    const bool full_auto_branch_entered = command.board1_auto_aim_flag
                                       && command.board1_total_or_partial_flag;
    if (full_auto_branch_entered) {
      command.board2_full_auto_branch = true;
      command.fallback_branch_used = false;
      command.linear = core::Vec3d::Zero();
      command.yaw_rate_rps = 0.0;
      command.linear_scale_applied = 1.0;
      command.yaw_rate_scale_applied = 1.0;
      command.valid = true;
      return command;
    }
    if (config_.tdf_online) {
      // TDF 分支使用遥控接收机速度而非上位机下行；仿真未接遥控时为零速。
      command.fallback_branch_used = false;
      command.linear = core::Vec3d::Zero();
      command.yaw_rate_rps = 0.0;
      command.linear_scale_applied = 1.0;
      command.yaw_rate_scale_applied = 1.0;
      command.valid = true;
      return command;
    }

    // 回退分支：Speed_ToCloud = (-vx, -vy, -vw / 300)。vx/vy 量纲按 mm/s
    // 进入轮速解算，因此物理速度 = 旋转后线速度 / 1000；yaw 已除 300。
    double vx_cloud = -command.board1_x_velocity;
    double vy_cloud = -command.board1_y_velocity;
    const double wz_cloud = -command.board1_z_rotation / 300.0;
    if (!std::isfinite(theta)) {
      vx_cloud = 0.0;
      vy_cloud = 0.0;
    }
    command.linear = {(c * vx_cloud - s * vy_cloud) / 1000.0,
                      (s * vx_cloud + c * vy_cloud) / 1000.0, 0.0};
    command.yaw_rate_rps = wz_cloud;
    command.fallback_branch_used = true;
    command.linear_scale_applied = 1000.0;
    command.yaw_rate_scale_applied = 300.0;
    command.valid = true;
    return command;
  }

  bool SimMcu::accept(const driver::SerialMessage& downlink,
                      std::int64_t now_ns) {
    if (downlink.size != driver::kSentryDownlinkFrameSize
        || !driver::verifySentryCrc8(downlink.bytes.data(), downlink.size)) {
      ++stats_.downlink_crc_errors;
      return false;
    }
    driver::SentrySendPacket packet{};
    std::memcpy(&packet, downlink.bytes.data(),
                driver::kSentryDownlinkFrameSize);
    if (packet.frame_header1 != driver::kSentryFrameHeader1
        || packet.frame_header2 != driver::kSentryFrameHeader2
        || packet.protocol_version != driver::kSentryProtocolVersion
        || packet.data_size != driver::kSentryDownlinkDataSize) {
      ++stats_.downlink_crc_errors;
      return false;
    }
    if (packet.chassis_controllable
            != static_cast<std::uint8_t>(
                driver::SentryChassisControl::kMcuLocked)
        && packet.chassis_controllable
               != static_cast<std::uint8_t>(
                   driver::SentryChassisControl::kUpperControl)) {
      ++stats_.downlink_crc_errors;
      return false;
    }
    if (!std::isfinite(packet.displacement_target_velocity_x)
        || !std::isfinite(packet.displacement_target_velocity_y)
        || !std::isfinite(packet.displacement_target_velocity_yaw)) {
      ++stats_.downlink_crc_errors;
      return false;
    }
    const auto decoded = decodeDownlink(packet, now_ns);
    if (!decoded.valid) {
      ++stats_.downlink_crc_errors;
      return false;
    }
    last_command_ = decoded;
    ++stats_.downlink_accepted;
    return true;
  }

  void SimMcu::reset() {
    rng_.seed(config_.seed);
    has_observation_ = false;
    connected_ = true;
    now_ns_ = 0;
    next_emit_ns_ = 0;
    latest_joints_ = {};
    latest_imu_ = {};
    mark_ = 0;
    pending_.clear();
    order_ = 0;
    last_uplink_sample_ns_ = -1;
    last_command_ = {};
    stats_ = {};
  }

  void SimMcu::setConnected(bool connected) noexcept {
    connected_ = connected;
    if (!connected_) {
      pending_.clear();
    }
  }
}  // namespace pure::simulation
