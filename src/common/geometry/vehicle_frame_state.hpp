#pragma once

#include <Eigen/Geometry>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <optional>
#include <shared_mutex>
#include <string>

namespace pure::common {
  /// @brief 单个旋转关节的关节角与角速度样本。
  struct JointSample {
    double position_rad{0.0};    ///< 关节角，rad，连续多圈不做卷绕。
    double velocity_radps{0.0};  ///< 关节角速度，rad/s。
  };

  /// @brief MCU 反馈中各类字段的有效性位掩码。
  enum FeedbackValidity : std::uint32_t {
    kBigYawValid = 1u << 0,      ///< 大 Yaw 编码器有效。
    kRollValid = 1u << 1,        ///< Roll 编码器有效。
    kSmallYawValid = 1u << 2,    ///< 小 Yaw 编码器有效。
    kPitchValid = 1u << 3,       ///< Pitch 编码器有效。
    kChassisImuValid = 1u << 4,  ///< 底盘 IMU 四元数与角速度有效。
    kTimestampValid = 1u << 5,   ///< 接收时间与采样时间有效。
  };

  /// @brief 经协议层解码后的统一电控反馈快照。
  /// @note 关节角已按协议标定转换为 FLU 物理量，大 Yaw 保持连续多圈值。
  struct McuFeedback {
    std::int64_t sample_ns{0};       ///< 估计采样时刻，单调时钟，ns。
    std::int64_t receive_ns{0};      ///< 上位机接收时刻，单调时钟，ns。
    std::int64_t uncertainty_ns{0};  ///< 采样时刻不确定度上界，ns。
    std::uint64_t session{0};        ///< 设备/编码器重启后的会话编号。
    std::uint64_t sequence{0};       ///< 解码层帧序号。

    JointSample yaw_big;    ///< 大 Yaw 关节。
    JointSample roll;       ///< Roll 关节。
    JointSample yaw_small;  ///< 小 Yaw 关节。
    JointSample pitch;      ///< Pitch 关节。

    Eigen::Quaterniond chassis_orientation{Eigen::Quaterniond::Identity()};
    ///< 底盘 IMU 姿态，仅在 kChassisImuValid 置位时可信。
    Eigen::Vector3d chassis_gyro{Eigen::Vector3d::Zero()};
    ///< 底盘 IMU 角速度，IMU/车体系，rad/s。

    std::uint32_t valid_mask{0};          ///< FeedbackValidity 位集合。
    std::uint8_t mark{0};                 ///< 协议递增标志，仅用于丢帧统计。
    std::uint8_t color{0};                ///< 阵营颜色字段。
    std::uint8_t auto_aim_switch{0};      ///< 自瞄开关反馈。
    std::uint8_t gimbal_controllable{0};  ///< 云台控制权反馈。

    /// @brief 检查大 Yaw 编码器是否有效。
    bool bigYawValid() const noexcept {
      return (valid_mask & kBigYawValid) != 0u;
    }
    /// @brief 检查 Roll 编码器是否有效。
    bool rollValid() const noexcept {
      return (valid_mask & kRollValid) != 0u;
    }
    /// @brief 检查小 Yaw 编码器是否有效。
    bool smallYawValid() const noexcept {
      return (valid_mask & kSmallYawValid) != 0u;
    }
    /// @brief 检查 Pitch 编码器是否有效。
    bool pitchValid() const noexcept {
      return (valid_mask & kPitchValid) != 0u;
    }
    /// @brief 检查底盘 IMU 是否有效。
    bool chassisImuValid() const noexcept {
      return (valid_mask & kChassisImuValid) != 0u;
    }
    /// @brief 检查时间戳元数据是否有效。
    bool timestampValid() const noexcept {
      return (valid_mask & kTimestampValid) != 0u;
    }
  };

  /// @brief 反馈历史缓存与插值的时间阈值。
  struct HistoryOptions {
    std::int64_t duration_ns{2000000000};  ///< 历史保留时长，ns，默认 2 s。
    std::int64_t max_gap_ns{20000000};     ///< 允许插值的最大相邻样本间隔，ns。
    std::int64_t max_age_ns{30000000};     ///< 无新样本时的最大有效年龄，ns。
    std::int64_t max_wait_ns{
        10000000};  ///< 等待未来样本形成夹逼的默认上限，ns。
  };

  /// @brief 校验历史阈值必须为有限正数，且 max_gap/max_age/max_wait 不超过
  /// duration。
  /// @param[in] options 待校验的历史阈值。
  /// @throws std::invalid_argument 任一项非正或 gap/age/wait 大于 duration。
  void validateHistoryOptions(const HistoryOptions& options);

  /// @brief 反馈写入历史缓存的结果。
  enum class PushStatus : std::uint8_t {
    kAccepted,                ///< 同一会话内按时间递增写入。
    kNewSession,              ///< 会话递增，清空旧历史后写入。
    kRejectedTimeRegression,  ///< 时间戳非递增被拒绝。
    kRejectedSession,         ///< 会话回退被拒绝。
    kRejectedInvalid,         ///< 数值非有限或必要编码器有效性缺失。
  };

  /**
   * @brief 有界 MCU 反馈历史，支持按时间二分查找与插值。
   * @note 单写多读，内部使用 std::shared_mutex。禁止跨会话插值；相邻样本
   *       间隔超过 max_gap_ns 时返回空，不做外推。关节角/速度线性插值，
   *       底盘四元数采用同半球 SLERP。
   */
  class McuFeedbackHistory {
  public:
    /// @brief 构造历史缓存。
    /// @param[in] options 时间阈值，必须通过 validateHistoryOptions。
    explicit McuFeedbackHistory(HistoryOptions options = {});

    /**
     * @brief 写入一条反馈样本，同一会话要求时间严格递增。
     * @param[in] feedback 解码后的反馈；关节与 IMU 数值必须有限。
     * @return 写入结果；时间回退、会话回退或非法数据会被拒绝。
     * @note 新会话会清空旧历史。mark 模 256 跳号累计到 droppedFrames()。
     */
    PushStatus push(const McuFeedback& feedback);

    /**
     * @brief 查询指定时刻的反馈，必要时在相邻样本间插值。
     * @param[in] stamp_ns 目标采样时刻，ns。
     * @param[in] session 要求匹配的会话编号。
     * @return 插值结果；无覆盖、会话不符或间隔超限时返回空。
     */
    std::optional<McuFeedback> at(std::int64_t stamp_ns,
                                  std::uint64_t session) const;

    /// @brief 返回最新一条反馈副本；历史为空时返回空。
    std::optional<McuFeedback> latest() const;

    /// @brief 清空历史并设置当前会话编号。
    /// @param[in] session 新会话编号。
    void reset(std::uint64_t session);

    /// @brief 返回当前历史样本数。
    std::size_t size() const noexcept;

    /// @brief 返回当前会话编号；尚无样本时为 0。
    std::uint64_t session() const noexcept;

    /// @brief 返回由 mark 跳号估计的累计丢帧数。
    std::uint64_t droppedFrames() const noexcept;

    /// @brief 返回 mark 跳号事件次数。
    std::uint64_t markGapEvents() const noexcept;

  private:
    HistoryOptions options_;
    mutable std::shared_mutex mutex_;
    std::deque<McuFeedback> samples_;
    std::uint64_t session_{0};
    bool has_session_{false};
    bool has_mark_{false};
    std::uint8_t last_mark_{0};
    std::uint64_t dropped_frames_{0};
    std::uint64_t mark_gap_events_{0};
  };

  /// @brief 单个旋转关节的安装几何与零位标定。
  /// @note 关节有效角 q_eff = sign * (q_feedback - zero_rad)，
  ///       刚体变换 parent_from_child = parent_from_axis *
  ///       Rot(axis, q_eff) * rotor_from_child。
  struct JointMountCalibration {
    Eigen::Isometry3d parent_from_axis{Eigen::Isometry3d::Identity()};
    ///< 关节父坐标系到关节轴固定坐标系的变换。
    Eigen::Isometry3d rotor_from_child{Eigen::Isometry3d::Identity()};
    ///< 关节转子坐标系到子连杆坐标系的固定变换。
    Eigen::Vector3d axis{0.0, 0.0, 1.0};  ///< 关节轴单位向量，轴坐标系表达。
    double sign{1.0};                     ///< 方向符号，仅允许 +1 或 -1。
    double zero_rad{0.0};                 ///< 零位偏置，rad。
  };

  /// @brief 将关节反馈按标定转换为有效关节角与角速度。
  /// @param[in] joint 关节标定几何与符号。
  /// @param[in] raw 解码后的反馈样本。
  /// @return 有效关节角与角速度；sign 为 ±1。
  JointSample applyJointCalibration(const JointMountCalibration& joint,
                                    const JointSample& raw) noexcept;

  /// @brief 雷达/IMU 刚体挂载的父坐标系与固定外参。
  struct MountCalibration {
    std::string parent{
        "chassis"};  ///< 父坐标系名称：chassis / gimbal_* / camera。
    Eigen::Isometry3d parent_from_imu{Eigen::Isometry3d::Identity()};
    ///< 父坐标系到 LIO IMU 的固定外参。
  };

  /// @brief LIO 雷达挂载类型。
  enum class MountKind : std::uint8_t {
    kChassis,  ///< 雷达与底盘固连。
    kGimbal,   ///< 雷达安装在大 Yaw 云台链路上。
  };

  /// @brief 统一整车标定：关节链、挂载外参、历史与命令门限。
  struct VehicleCalibration {
    MountCalibration chassis_mount;  ///< chassis 挂载外参。
    MountCalibration gimbal_mount{"gimbal_big_yaw",
                                  Eigen::Isometry3d::Identity()};
    ///< gimbal 挂载外参，默认挂在大 Yaw 云台。

    JointMountCalibration yaw_big;    ///< 大 Yaw 关节。
    JointMountCalibration roll;       ///< Roll 关节。
    JointMountCalibration yaw_small;  ///< 小 Yaw 关节。
    JointMountCalibration pitch;      ///< Pitch 关节。

    Eigen::Isometry3d imu_from_lidar{Eigen::Isometry3d::Identity()};
    ///< T_IL：雷达雷达到 LIO IMU 的固定外参。
    Eigen::Isometry3d pitch_from_camera{Eigen::Isometry3d::Identity()};
    ///< Pitch 连杆到相机机械系的固定外参。
    Eigen::Isometry3d camera_from_optical{Eigen::Isometry3d::Identity()};
    ///< 相机机械系到光学坐标系的变换。
    Eigen::Isometry3d base_from_chassis_imu{Eigen::Isometry3d::Identity()};
    ///< T_B,chassis_imu：底盘到独立底盘 IMU 的固定外参。

    HistoryOptions history;            ///< 反馈历史与有效期阈值。
    double max_angle_error_rad{0.03};  ///< 指令变换允许的角度误差预算，rad。
    MountKind active_mount{MountKind::kChassis};  ///< 默认输出挂载构型。
    bool monitor_only{true};  ///< 仅监测，禁止下发底盘速度命令。

    bool rotate_chassis_to_cloud{true};  ///< 下发前是否旋转到大 Yaw 云台系。
    double linear_velocity_scale{1.0};   ///< 下发线速度量纲缩放。
    double yaw_rate_scale{1.0};          ///< 下发角速度量纲缩放。
    double vx_sign{1.0};                 ///< 下发 x 速度符号。
    double vy_sign{1.0};                 ///< 下发 y 速度符号。
    double wz_sign{1.0};                 ///< 下发 yaw 角速度符号.
    std::string command_profile{"si_cloud"};  ///< 协议命令画像名称。

    std::int64_t rx_delay_ns{0};           ///< 协议接收延迟标定，ns。
    std::int64_t uncertainty_ns{5000000};  ///< 默认时间不确定度，ns。
    bool clock_calibrated{false};          ///< 传输延迟是否已实车标定。
  };

  /// @brief 校验标定几何、符号、外参与阈值是否合法。
  /// @param[in] calibration 待校验的整车标定。
  /// @throws std::invalid_argument 存在非有限值、零轴、非 ±1 符号或非法变换。
  void validateVehicleCalibration(const VehicleCalibration& calibration);

  /// @brief 单时刻不可变整车坐标系快照，所有动态边来自同一反馈样本。
  struct FrameSnapshot {
    std::int64_t stamp_ns{0};        ///< 快照对应时间（或插值目标时间），ns。
    std::int64_t valid_until_ns{0};  ///< 快照有效期限，ns。
    std::uint64_t session{0};        ///< 反馈会话编号。
    MountKind mount{MountKind::kChassis};  ///< 本快照使用的雷达挂载构型。

    Eigen::Isometry3d base_from_big_yaw{Eigen::Isometry3d::Identity()};
    ///< T_B,G：大 Yaw 云台在底盘系中的位姿。
    Eigen::Isometry3d base_from_roll{Eigen::Isometry3d::Identity()};
    ///< T_B,R：Roll 连杆在底盘系中的位姿。
    Eigen::Isometry3d base_from_small_yaw{Eigen::Isometry3d::Identity()};
    ///< T_B,Y：小 Yaw 连杆在底盘系中的位姿。
    Eigen::Isometry3d base_from_pitch{Eigen::Isometry3d::Identity()};
    ///< T_B,P：Pitch 连杆在底盘系中的位姿。
    Eigen::Isometry3d base_from_camera{Eigen::Isometry3d::Identity()};
    ///< T_B,C：相机机械系在底盘系中的位姿。
    Eigen::Isometry3d base_from_imu{Eigen::Isometry3d::Identity()};
    ///< T_B,I：LIO 跟踪 IMU 在底盘系中的位姿。
    Eigen::Isometry3d imu_from_base{Eigen::Isometry3d::Identity()};
    ///< T_I,B：底盘的逆变换，供 TrackingFromBase 使用。
    Eigen::Isometry3d base_from_lidar{Eigen::Isometry3d::Identity()};
    ///< T_B,L = T_B,I * T_I,L。
    Eigen::Isometry3d base_from_optical{Eigen::Isometry3d::Identity()};
    ///< T_B,O = T_B,C * T_C,O。

    Eigen::Vector3d relative_linear_velocity{Eigen::Vector3d::Zero()};
    ///< r_dot^I：底盘原点在 IMU 系中的相对线速度，m/s。
    Eigen::Vector3d relative_angular_velocity{Eigen::Vector3d::Zero()};
    ///< omega_IB^I：底盘相对 IMU 的角速度，IMU 系表达，rad/s。

    McuFeedback feedback;  ///< 原始或插值后的反馈样本。
  };

  /**
   * @brief 由 MCU 关节反馈维护完整整车坐标系与相对运动学历史。
   * @note 单写多读；本类提供的时间快照不可变，避免多线程读到混合时刻的边。
   *       支持单大 Yaw 与多关节祖先链，严格按刚体运动学解析计算
   *       relative_linear_velocity 与 relative_angular_velocity。
   */
  class VehicleFrameState {
  public:
    /// @brief 使用标定构造状态维护器。
    /// @param[in] calibration 已校验的整车标定。
    explicit VehicleFrameState(const VehicleCalibration& calibration = {});

    /// @brief 写入一条 MCU 反馈，行为同 McuFeedbackHistory::push。
    /// @param[in] feedback 解码后的反馈。
    /// @return 写入结果。
    PushStatus ingest(const McuFeedback& feedback);

    /**
     * @brief 查询指定时刻的不可变坐标系快照。
     * @param[in] stamp_ns 目标时刻，ns。
     * @param[in] session 要求匹配的会话编号。
     * @param[in] mount 雷达挂载构型，默认使用标定中的 active_mount。
     * @return 快照；无覆盖或会话不符时返回空。
     */
    std::optional<FrameSnapshot> sample(std::int64_t stamp_ns,
                                        std::uint64_t session,
                                        MountKind mount) const;
    /// @brief 以标定 active_mount 查询指定时刻快照。
    std::optional<FrameSnapshot> sample(std::int64_t stamp_ns,
                                        std::uint64_t session) const;

    /**
     * @brief 用最近反馈生成当前时刻快照。
     * @param[in] now_ns 当前单调时刻，ns。
     * @param[in] mount 雷达挂载构型，默认使用标定中的 active_mount。
     * @return 新鲜度满足 max_age_ns 的快照；超时或数值非法返回空。
     */
    std::optional<FrameSnapshot> latest(std::int64_t now_ns,
                                        MountKind mount) const;
    /// @brief 以标定 active_mount 查询最近快照。
    std::optional<FrameSnapshot> latest(std::int64_t now_ns) const;

    /// @brief 清空历史并设置会话编号。
    void reset(std::uint64_t session);

    /// @brief 等待指定时刻样本形成夹逼或超时。
    /// @param[in] stamp_ns 目标时刻，ns。
    /// @param[in] session 要求匹配的会话编号。
    /// @param[in] timeout_ns 最大等待时长，ns。
    /// @return 在超时前可获得覆盖样本时返回 true。
    bool waitForSample(std::int64_t stamp_ns, std::uint64_t session,
                       std::int64_t timeout_ns) const;

    /// @brief 返回当前历史样本数。
    std::size_t historySize() const noexcept;
    /// @brief 返回当前会话编号。
    std::uint64_t currentSession() const noexcept;
    /// @brief 返回由 mark 跳号估计的累计丢帧数。
    std::uint64_t droppedFrames() const noexcept;
    /// @brief 返回构造时标定配置副本。
    const VehicleCalibration& calibration() const noexcept {
      return calibration_;
    }

  private:
    FrameSnapshot buildSnapshot(const McuFeedback& feedback,
                                MountKind mount) const;

    VehicleCalibration calibration_;
    McuFeedbackHistory history_;
    mutable std::mutex wait_mutex_;
    mutable std::condition_variable wait_cv_;
  };

  /// @brief 由标定构造一个与底盘/云台无关的单位反馈，用于默认参数测试。
  /// @return 四个编码器与时间戳有效、IMU 无效的零位反馈。
  McuFeedback makeNeutralFeedback();
}  // namespace pure::common
