#pragma once

#include <cstdint>
#include <string>

#include "factory/abstract.hpp"

namespace pure::core {

  /// @brief 硬件驱动产品类别。
  enum class DriverModule : std::uint8_t { kLivox, kSerial, kHik };

  /// @brief 驱动生命周期；init 准备资源，start 启动采集线程。
  class IDriver : public IProduct {
  public:
    /// @brief 返回硬件类别。
    virtual DriverModule module() const noexcept = 0;
    /// @brief 启动已初始化的驱动，失败抛异常；重复启动保持运行。
    virtual void start() = 0;
    /// @brief 停止采集并等待线程退出；可重复调用。
    virtual void stop() = 0;
    /// @brief 查询采集线程是否运行。
    virtual bool running() const noexcept = 0;
    /// @brief 返回共享内存接收通道名称；仅 init 成功后保证可连接。
    virtual const std::string& sharedMemoryName() const noexcept = 0;
    /// @brief 返回实际输出频率，Hz；不足两个样本或停止时为 0。
    double getFreq() const noexcept override = 0;
  };

  /// @brief 仅创建硬件驱动产品的抽象工厂。
  class IDriverFactory : public ITypedFactory<IDriver> {};

  /// @brief 用配置回调或默认构造创建独立驱动。
  /// @tparam Product 实现 IDriver 的具体驱动。
  template <typename Product>
  using DriverFactory = ConcreteFactory<Product, IDriverFactory>;

}  // namespace pure::core
