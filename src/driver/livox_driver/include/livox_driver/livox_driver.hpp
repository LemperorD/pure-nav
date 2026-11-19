#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "factory/driver_factory.hpp"
#include "driver_frequency.hpp"
#include "livox_driver/blocking_queue.hpp"
#include "livox_driver/livox_types.hpp"
#include "shared_ring_buffer.hpp"

namespace pure {
  namespace driver {

    class LivoxSdkRuntime;  // 定义在 livox_driver.cpp：SDK 生命周期 +
                            // 全局回调路由

    using PointCloudCallback = std::function<void(const PointCloudFrame&)>;
    using ImuCallback = std::function<void(const ImuSample&)>;

    /// @brief Livox 雷达产品；生命周期串行调用，SDK
    /// 回调与两个工作线程分工采集。
    class LivoxDriver final : public core::IDriver {
    public:
      /// @brief 创建未配置的驱动，兼容 start(config) 入口。
      LivoxDriver();
      /// @brief 保存配置，构造时不打开硬件。
      /// @param config 设备与共享内存配置。
      explicit LivoxDriver(LivoxConfig config);
      /// @brief 停止工作线程并释放 SDK 与共享内存。
      ~LivoxDriver() override;
      LivoxDriver(const LivoxDriver&) = delete;
      LivoxDriver& operator=(const LivoxDriver&) = delete;

      /// @brief 校验配置并创建共享内存环；运行中禁止重置。
      void init() override;
      /// @brief 使用构造配置启动已初始化的产品，失败抛异常。
      void start() override;
      /// @brief 兼容入口：创建共享内存并启动 SDK 与采集线程。
      /// @param config 本次启动配置；已有环的名称和容量必须一致。
      /// @return 启动成功返回 true；不代表雷达已连接，重复启动返回 false。
      bool start(const LivoxConfig& config);
      /// @brief 注销路由、唤醒并等待工作线程，然后释放 SDK 引用；可重复调用。
      void stop() override;
      /// @brief 查询采集线程是否运行，与设备连接状态分开。
      bool running() const noexcept override {
        return running_.load();
      }
      /// @brief 返回雷达驱动类别。
      core::DriverModule module() const noexcept override;
      /// @brief 返回点云帧平均 Hz；仅惯性模式统计惯性样本 Hz，停止时为 0。
      double getFreq() const noexcept override;
      /// @brief 返回跨进程消息环名称。
      const std::string& sharedMemoryName() const noexcept override;

      /// @brief 等待目标雷达被发现并绑定。
      /// @param timeout_ms 超时毫秒数；0 只查询当前状态，负值无限等待。
      /// @return 已绑定返回 true，超时返回 false。
      bool waitForLidar(int timeout_ms);
      /// @brief 查询是否已经绑定目标雷达。
      bool connected() const {
        return connected_.load();
      }
      /// @brief 返回 SDK 中的设备句柄。
      uint32_t handle() const {
        return handle_.load();
      }
      /// @brief 返回绑定设备的序列号副本。
      std::string serialNumber() const;
      /// @brief 返回绑定设备的地址副本。
      std::string lidarIp() const;
      /// @brief 返回绑定设备型号，尚未绑定时为未知。
      LidarModel model() const {
        return model_.load();
      }
      /// @brief 返回本次会话配置；调用方不得跨 init/start 留存引用。
      const LivoxConfig& config() const {
        return config_;
      }

      /// @brief 设置点云工作线程的同步消费回调。
      /// @param callback 可为空；回调中禁止 stop
      /// 或长时间阻塞，数据仅在调用期间有效。
      void setPointCloudCallback(PointCloudCallback callback);
      /// @brief 设置惯性工作线程的同步消费回调。
      /// @param callback 可为空；回调中禁止 stop 或长时间阻塞。
      void setImuCallback(ImuCallback callback);
      /// @brief 获取最近点云帧的深拷贝。
      /// @param frame 接收点云副本。
      /// @return 尚无点云返回 false。
      bool latestFrame(PointCloudFrame& frame) const;
      /// @brief 获取最近惯性样本的副本。
      /// @param sample 接收样本副本。
      /// @return 尚无样本返回 false。
      bool latestImu(ImuSample& sample) const;
      /// @brief 返回累计包数、帧数与队列丢弃统计快照。
      LivoxStats stats() const;
      /// @brief 清除累计数据统计，不影响当前会话的频率统计。
      void resetStats();

    private:
      friend class LivoxSdkRuntime;

      // ---- 以下方法在 SDK 回调线程里执行，必须保持非阻塞 ----
      bool accepts(uint32_t handle, const char* sn) const;
      void bindLidar(uint32_t handle, uint8_t dev_type, const char* sn,
                     const char* ip);
      void onRawPointPacket(const RawPacket& packet);
      void onRawImuPacket(const RawPacket& packet);
      void onSdkPushMessage(uint8_t dev_type, const std::string& info);

      // ---- 工作线程 ----
      void pointThreadMain();
      void imuThreadMain();
      void publishFrame(PointCloudFrame& frame);
      void publishImu(const ImuSample& sample);

      void configureLidar(uint32_t handle);

      // ---- 配置（start() 里写一次，之后只读）----
      LivoxConfig config_;
      std::unique_ptr<common::SharedRingBuffer<LivoxMessage>> shm_;
      DriverFrequency frequency_;

      std::mutex lifecycle_mutex_;  // 串行化 start()/stop()

      std::atomic<bool> running_;
      std::atomic<bool> connected_;
      std::atomic<uint32_t> handle_;
      std::atomic<LidarModel> model_;

      bool point_enabled_;
      bool imu_enabled_;
      bool imu_acc_is_g_;
      bool imu_gyro_is_rad_s_;
      int frame_timeout_ms_;

      mutable std::mutex lidar_mutex_;
      std::condition_variable lidar_cv_;
      std::string sn_;
      std::string ip_;

      BlockingQueue<RawPacket> point_queue_;
      BlockingQueue<ImuSample> imu_queue_;
      FrameAssembler assembler_;

      std::thread point_thread_;
      std::thread imu_thread_;

      mutable std::mutex callback_mutex_;
      PointCloudCallback point_callback_;
      ImuCallback imu_callback_;

      mutable std::mutex latest_mutex_;
      PointCloudFrame latest_frame_;
      ImuSample latest_imu_;
      bool has_frame_;
      bool has_imu_;

      std::atomic<uint64_t> st_packets_received_;
      std::atomic<uint64_t> st_packets_dropped_;
      std::atomic<uint64_t> st_frames_published_;
      std::atomic<uint64_t> st_frames_incomplete_;
      std::atomic<uint64_t> st_points_published_;
      std::atomic<uint64_t> st_imu_packets_received_;
      std::atomic<uint64_t> st_imu_samples_published_;
      std::atomic<uint64_t> st_imu_dropped_;
    };

    /// @brief Livox 具体工厂，支持配置注入。
    using LivoxDriverFactory = core::DriverFactory<LivoxDriver>;

  }  // namespace driver
}  // namespace pure
