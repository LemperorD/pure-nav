#pragma once

#include "driver_monitor.hpp"
#include "hik_driver/hik_driver.hpp"

namespace pure::driver::test_ui {
  /** @brief 从相机共享内存实际读取的诊断状态；不会打开 MVS SDK。 */
  struct CameraSnapshot {
    bool attached{false};          ///< 是否连接共享内存。
    uint64_t frames{0};            ///< 本消费者成功读取的完整帧数。
    uint64_t missed{0};            ///< 跳过的共享内存发布数，不等同于网络丢帧。
    uint64_t invalid{0};           ///< 非法图像或读取异常数。
    double fps{0};                 ///< 本消费者平均接收 Hz。
    Clock::time_point received{};  ///< 最近取到新帧的主机单调时间。
    std::string error;             ///< 最近连接或读取错误。
    std::shared_ptr<const HikFrame> image;  ///< 最新 RGB8 完整图像副本。
  };
  /** @brief 可并发 poll/snapshot 的相机共享内存消费者。 */
  class CameraMonitor {
  public:
    /** @brief 保存相机共享内存名称与大小；无需安装 SDK 或连接硬件。 */
    explicit CameraMonitor(HikConfig config);
    /** @brief 读取最新帧，连接尚未就绪时每 500ms 重试。 */
    void poll();
    /** @brief 返回线程安全快照，图像通过只读智能指针共享。 */
    CameraSnapshot snapshot() const;

  private:
    HikConfig config_;
    std::unique_ptr<HikSharedMemory> memory_;
    mutable std::mutex mutex_;
    CameraSnapshot state_;
    DriverFrequency frequency_;
    Clock::time_point retry_{};
  };
}  // namespace pure::driver::test_ui
