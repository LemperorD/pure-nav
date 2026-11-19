#pragma once

#include <chrono>
#include <deque>
#include <memory>
#include <mutex>
#include <string>

#include "livox_driver/livox_types.hpp"
#include "shared_ring_buffer.hpp"

namespace pure::driver::test_ui {
  using Clock = std::chrono::steady_clock;

  /** @brief 共享内存消费快照；点云单位 m，IMU 单位 m/s² 和 rad/s。 */
  struct MonitorSnapshot {
    bool attached{false};      ///< 仅表示映射成功，不表示生产者仍在写入。
    std::string error;         ///< 最近一次连接失败原因。
    uint64_t messages{0};      ///< 成功读取的消息总数，包含启动时环内已有消息。
    uint64_t packets{0};       ///< 合法点云包数。
    uint64_t samples{0};       ///< 合法 IMU 样本数。
    uint64_t frames{0};        ///< 观察到完整帧边界的次数，不保证网络无丢包。
    uint64_t missed{0};        ///< 本消费者因环覆盖跳过的消息数。
    uint64_t invalid{0};       ///< 非法类别、尺寸、数值或超限点云包数。
    uint64_t time_rewinds{0};  ///< 同一数据通道内设备时间戳倒退次数。
    Clock::time_point last_point{};  ///< 最后读取合法点云包的主机单调时间。
    Clock::time_point last_imu{};    ///< 最后读取合法 IMU 的主机单调时间。
    uint64_t point_stamp_ns{0};      ///< 最近点云包的设备时间戳。
    uint8_t time_type{0};            ///< 最近点云包的 SDK 时间类型。
    uint32_t handle{0};              ///< 当前显示的雷达句柄。
    PointCloudFrame cloud;           ///< 最新完成帧或等待首个帧边界时的预览。
    ImuSample imu;                   ///< 最新 IMU 样本。
    std::deque<ImuSample> history;   ///< 最近至多 1000 个合法 IMU 样本。
  };

  /**
   * @brief Livox 共享内存诊断消费者；不初始化 SDK、不创建或删除生产者环。
   * @note poll() 与 snapshot() 可并发调用；仅支持显示一台雷达。
   *       驱动重启后须重启消费者以连接新的共享内存会话。
   */
  class DriverMonitor {
  public:
    /** @brief 使用与驱动一致的共享内存名称及容量；不在构造时等待连接。 */
    explicit DriverMonitor(const LivoxConfig& config);
    /** @brief 有界读取最多 512 条消息；连接未就绪时每 500ms 重试。 */
    void poll();
    /** @brief 返回线程安全的有界副本，不改变读取游标。 */
    MonitorSnapshot snapshot() const;

  private:
    void consume(const LivoxMessage& message, Clock::time_point now);
    void consumePoint(const RawPacket& packet, Clock::time_point now);

    LivoxConfig config_;
    std::unique_ptr<common::SharedRingBuffer<LivoxMessage>> ring_;
    mutable std::mutex mutex_;
    MonitorSnapshot state_;
    FrameAssembler assembler_;
    Clock::time_point retry_{};
  };
}  // namespace pure::driver::test_ui
