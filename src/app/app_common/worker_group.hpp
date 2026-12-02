#pragma once

#include <atomic>
#include <exception>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

namespace pure::app {

  /// @brief 管理一组协作线程，任一线程异常时请求整组停止。
  /// @note 创建、回收由协调线程执行；停止标志和异常记录允许并发访问。
  class WorkerGroup {
  public:
    /// @brief 离开作用域时请求停止并回收线程，避免异常路径遗留工作线程。
    ~WorkerGroup() {
      requestStop();
      joinAll();
    }

    /// @brief 启动工作线程，将其异常记录到线程组。
    /// @param work 有界返回或定期检查停止标志的任务。
    /// @return 可用于单独等待该线程的索引。
    template <class Work>
    std::size_t launch(Work work) {
      threads_.emplace_back([this, work = std::move(work)] {
        try {
          work();
        } catch (...) {
          fail(std::current_exception());
        }
      });

      return threads_.size() - 1;
    }

    /// @brief 提供给队列和周期循环的只读停止标志。
    const std::atomic<bool>& stopFlag() const noexcept {
      return stop_;
    }

    /// @brief 请求协作停止；不会强行中断正在执行的算法。
    void requestStop() noexcept {
      stop_ = true;
    }

    /// @brief 保存首个异常并请求其他线程停止。
    /// @param error 输入、输出或工作线程捕获的异常。
    void fail(std::exception_ptr error) {
      std::lock_guard<std::mutex> lock(error_mutex_);
      if (!error_) {
        error_ = error;
      }

      requestStop();
    }

    /// @brief 等待指定工作线程结束，用于先排空输入管线。
    /// @param index launch 返回的线程索引。
    void join(std::size_t index) {
      auto& thread = threads_.at(index);
      if (thread.joinable()) {
        thread.join();
      }
    }

    /// @brief 回收所有尚未回收的工作线程。
    void joinAll() {
      for (std::size_t index = 0; index < threads_.size(); ++index) {
        join(index);
      }
    }

    /// @brief 在线程全部回收后重新抛出首个异常。
    void rethrowIfFailed() const {
      if (error_) {
        std::rethrow_exception(error_);
      }
    }

  private:
    std::atomic<bool> stop_{false};
    std::mutex error_mutex_;
    std::exception_ptr error_;
    std::vector<std::thread> threads_;
  };

}  // namespace pure::app
