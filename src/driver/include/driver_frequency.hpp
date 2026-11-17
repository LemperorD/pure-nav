#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>

namespace pure::driver {
  /// @brief 使用单调时钟统计启动以来的平均输出频率；一个线程记录，多线程查询。
  class DriverFrequency {
  public:
    /// @brief 新会话开始时清除历史；采集线程停止后调用。
    void reset() noexcept {
      first_ = 0;
      last_ = 0;
      count_ = 0;
    }
    /// @brief 记录一条输出，由唯一采集线程调用。
    void tick() noexcept {
      const auto now = std::chrono::duration_cast<std::chrono::nanoseconds>(
                           std::chrono::steady_clock::now().time_since_epoch())
                           .count();
      if (count_.load() == 0) {
        first_.store(now);
      }
      last_.store(now);
      count_.fetch_add(1);
    }
    /// @brief 返回平均 Hz；少于两条输出时返回 0。
    double get() const noexcept {
      const auto count = count_.load();
      const auto elapsed = last_.load() - first_.load();
      return count > 1 && elapsed > 0 ? (count - 1) * 1e9 / elapsed : 0;
    }

  private:
    std::atomic<std::int64_t> first_{0}, last_{0};
    std::atomic<std::uint64_t> count_{0};
  };
}  // namespace pure::driver
