#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <thread>

namespace pure::app {

  /// @brief 按独立单调时钟运行任务，超时后跳过错过的周期。
  /// @param frequency_hz 目标频率，单位 Hz，范围为 (0, 10000]。
  /// @param stop 停止标志；任务本身也必须有界返回。
  /// @param tick 接收当前单调时刻和距上次调用的秒数。
  template <class Tick>
  void runPeriodic(double frequency_hz, const std::atomic<bool>& stop,
                   Tick tick) {
    if (!std::isfinite(frequency_hz) || frequency_hz <= 0
        || frequency_hz > 10000) {
      throw std::invalid_argument("worker frequency must be in (0,10000] Hz");
    }

    using Clock = std::chrono::steady_clock;
    const auto period = std::chrono::duration<double>(1 / frequency_hz);
    auto previous = Clock::now();

    while (!stop) {
      const auto now = Clock::now();
      tick(now, std::chrono::duration<double>(now - previous).count());
      previous = now;

      // 错过的周期不突发补算，避免慢算法引起持续积压。
      const auto deadline = now + period;
      while (!stop) {
        const auto remaining = std::chrono::duration<double>(deadline
                                                             - Clock::now());
        if (remaining.count() <= 0) {
          break;
        }

        std::this_thread::sleep_for(
            std::min(remaining, std::chrono::duration<double>(.01)));
      }
    }
  }

}  // namespace pure::app
