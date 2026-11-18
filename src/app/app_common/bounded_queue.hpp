#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <utility>

namespace pure::app {

  /// @brief 有界先进先出队列，满时背压输入，关闭后排空已接收数据。
  /// @tparam T 能够移动赋值的数据类型。
  template <class T>
  class BoundedQueue {
  public:
    /// @brief 设置容量；容量不能为零。
    /// @param capacity 队列允许同时保存的数据个数。
    explicit BoundedQueue(std::size_t capacity) : capacity_(capacity) {
      if (capacity == 0) {
        throw std::invalid_argument("queue capacity must be positive");
      }
    }

    /// @brief 等待空位后入队；取消或关闭时返回 false。
    /// @param value 交给消费者的数据。
    /// @param stop 整组工作线程的停止标志。
    /// @param cancelled 协调线程检查外部信号的回调。
    bool push(T value, const std::atomic<bool>& stop,
              const std::function<bool()>& cancelled) {
      std::unique_lock<std::mutex> lock(mutex_);
      while (!closed_ && !stop && !cancelled() && items_.size() == capacity_) {
        condition_.wait_for(lock, kStopPollInterval);
      }

      if (closed_ || stop || cancelled()) {
        return false;
      }

      items_.push_back(std::move(value));
      condition_.notify_all();
      return true;
    }

    /// @brief 取出最早的数据；停止或关闭且已排空时返回 false。
    /// @param value 接收出队数据。
    /// @param stop 整组工作线程的停止标志。
    bool pop(T& value, const std::atomic<bool>& stop) {
      std::unique_lock<std::mutex> lock(mutex_);
      while (!closed_ && !stop && items_.empty()) {
        condition_.wait_for(lock, kStopPollInterval);
      }

      if (stop || items_.empty()) {
        return false;
      }

      value = std::move(items_.front());
      items_.pop_front();
      condition_.notify_all();
      return true;
    }

    /// @brief 禁止后续入队，并唤醒等待中的生产者和消费者。
    void close() {
      std::lock_guard<std::mutex> lock(mutex_);
      closed_ = true;
      condition_.notify_all();
    }

  private:
    // 停止标志不属于队列条件变量，用有界等待保证取消响应。
    static constexpr auto kStopPollInterval = std::chrono::milliseconds(10);

    const std::size_t capacity_;
    std::mutex mutex_;
    std::condition_variable condition_;
    std::deque<T> items_;
    bool closed_{false};
  };

}  // namespace pure::app
