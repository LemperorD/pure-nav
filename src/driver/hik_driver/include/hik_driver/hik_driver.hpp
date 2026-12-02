#pragma once

#include <atomic>
#include <filesystem>
#include <memory>
#include <mutex>
#include <thread>

#include "driver_frequency.hpp"
#include "factory/driver_factory.hpp"
#include "hik_driver/hik_shared_memory.hpp"

namespace pure::driver {
  /** @brief MVS 相机配置；空 pixel_format 保留设备格式，输出始终为 RGB8。 */
  struct HikConfig {
    std::string transport{"usb"};    ///< usb 或 gige。
    std::string serial_number;       ///< 非空时优先按序列号选择设备。
    std::string camera_ip;           ///< GigE 可按当前 IP 选择，不修改设备 IP。
    uint32_t device_index{0};        ///< 在筛选后的设备列表中选择的索引。
    std::string pixel_format;        ///< MVS 像素格式名称，可留空。
    double frame_rate{30};           ///< 目标采集 Hz，实际输出受曝光等限制。
    double exposure_us{5000};        ///< 手动曝光时间 us。
    double gain{0};                  ///< 手动增益 dB。
    int white_balance{-1};           ///< -1 保留；0 关闭、1 连续、2 单次。
    bool trigger_mode{false};        ///< false 连续采集，true 等待外部触发。
    uint32_t trigger_source{2};      ///< MVS TriggerSource 枚举值。
    uint32_t trigger_activation{0};  ///< MVS TriggerActivation 枚举值。
    uint32_t timeout_ms{200};        ///< 单次取帧最长等待 ms，限制停止延迟。
    std::string shm_name{"/pure_nav_hik"};  ///< 最新 RGB8 图像共享内存名称。
    std::size_t max_frame_bytes{24 * 1024 * 1024};  ///< 像素区最大字节数。
    /** @brief 校验配置；非法值抛出 invalid_argument。 */
    void validate() const;
  };
  /** @brief 返回仓库 config/driver/hik.yaml 的绝对路径。 */
  std::filesystem::path defaultHikConfigPath();
  /** @brief 从 YAML 加载并校验相机配置，不访问硬件。 */
  HikConfig loadHikConfig(
      const std::filesystem::path& path = defaultHikConfigPath());

  /** @brief MVS 相机驱动产品；独立采集线程转换 RGB8 后发布共享内存。 */
  class HikDriver final : public core::IDriver {
  public:
    /** @brief 保存配置，构造时不打开设备。 */
    explicit HikDriver(HikConfig config = {});
    /** @brief 停止线程、关闭设备并释放本实例创建的共享内存。 */
    ~HikDriver() override;
    /** @brief 枚举并打开设备、配置参数、创建共享内存；运行中禁止调用。 */
    void init() override;
    /** @brief 启动采集；需要 init 成功，重复启动无操作。 */
    void start() override;
    /** @brief 停止并等待取帧线程；可重复调用，正常停止后可再 start。 */
    void stop() override;
    /** @brief 返回 kHik。 */
    core::DriverModule module() const noexcept override;
    /** @brief 采集线程是否存活；超时可等待，其他 SDK 错误使线程停止。 */
    bool running() const noexcept override;
    /** @brief 返回本次 start 以来成功发布帧的平均 Hz，停止时为 0。 */
    double getFreq() const noexcept override;
    /** @brief 返回图像共享内存名称。 */
    const std::string& sharedMemoryName() const noexcept override;

  private:
    struct Device;
    void run() noexcept;
    void release() noexcept;
    HikConfig config_;
    std::unique_ptr<Device> device_;
    std::unique_ptr<HikSharedMemory> image_;
    std::atomic<bool> running_{false};
    std::thread worker_;
    std::mutex lifecycle_;
    DriverFrequency frequency_;
  };
  /** @brief 通过配置构造回调创建 HikDriver 的具体工厂。 */
  using HikDriverFactory = core::DriverFactory<HikDriver>;
}  // namespace pure::driver
