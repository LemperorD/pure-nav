#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "driver_frequency.hpp"
#include "factory/driver_factory.hpp"
#include "shared_ring_buffer.hpp"

namespace pure::driver {
  /// @brief 允许配置的串口标准波特率白名单。
  inline constexpr std::array<unsigned, 8> kSupportedSerialBaudRates = {
      9600u, 19200u, 38400u, 57600u, 115200u, 230400u, 460800u, 921600u};

  /**
   * @brief 检查波特率是否在统一的串口白名单中。
   * @param[in] baud 待检查的波特率。
   * @return 属于支持列表时返回 true。
   * @note CLI `--baud` 与 serial.yaml 解析共用该函数，避免两处支持范围不一致。
   */
  bool isValidSerialBaud(unsigned baud) noexcept;

  /// @brief 串口字节块；一次读取不保证是完整协议帧，时间为主机单调时钟 ns。
  struct SerialMessage {
    std::uint64_t timestampNs{0};            ///< 接收或发送提交时间。
    std::uint32_t size{0};                   ///< 有效字节数，最大 1024。
    std::array<std::uint8_t, 1024> bytes{};  ///< 原始字节。
  };
  /// @brief Linux 原始串口与共享内存通道配置。
  struct SerialConfig {
    std::string device{"/dev/ttyUSB0"};  ///< 串口设备。
    unsigned baud{
        115200};  ///< 支持
                  ///< 9600、19200、38400、57600、115200、230400、460800、921600。
    std::string shmName{"/pure_nav_serial"};  ///< 接收环名称；发送环追加 _tx。
    std::size_t capacity{256};                ///< 每个环的消息槽数。
  };
  std::filesystem::path defaultSerialConfigPath();
  SerialConfig loadSerialConfig(
      const std::filesystem::path& path = defaultSerialConfigPath());

  /// @brief 原始 8N1 串口产品，工作线程负责接收和共享内存发送请求。
  class SerialDriver final : public core::IDriver {
  public:
    /// @brief 保存配置，构造时不打开硬件。
    /// @param config 设备、波特率及共享内存配置。
    explicit SerialDriver(SerialConfig config = {});
    /// @brief 停止线程并释放硬件与共享内存。
    ~SerialDriver() override;
    /// @brief 打开串口并排他创建接收及发送环；运行时禁止重置。
    void init() override;
    /// @brief 启动已初始化的收发线程。
    void start() override;
    /// @brief 请求停止并等待收发线程退出。
    void stop() override;
    /// @brief 返回串口产品类别。
    core::DriverModule module() const noexcept override;
    /// @brief 查询工作线程状态；设备错误后为 false。
    bool running() const noexcept override;
    /// @brief 返回接收字节块的平均频率，Hz。
    double getFreq() const noexcept override;
    /// @brief 返回接收环名称，发送环名称追加 _tx。
    const std::string& sharedMemoryName() const noexcept override;

  private:
    void run() noexcept;
    void release() noexcept;
    SerialConfig config_;
    int fd_{-1};
    std::unique_ptr<common::SharedRingBuffer<SerialMessage>> rx_, tx_;
    std::atomic<bool> running_{false};
    std::thread worker_;
    std::mutex lifecycle_;
    DriverFrequency frequency_;
  };
  /// @brief 串口具体工厂；通过构造回调注入 SerialConfig。
  using SerialDriverFactory = core::DriverFactory<SerialDriver>;
}  // namespace pure::driver
