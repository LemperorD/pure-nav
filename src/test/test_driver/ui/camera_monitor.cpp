#include "camera_monitor.hpp"

namespace pure::driver::test_ui {
  CameraMonitor::CameraMonitor(HikConfig config) : config_(std::move(config)) {
  }
  void CameraMonitor::poll() {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = Clock::now();
    if (!memory_) {
      if (now < retry_) {
        return;
      }
      retry_ = now + std::chrono::milliseconds(500);
      try {
        memory_ = std::make_unique<HikSharedMemory>(
            config_.shm_name, config_.max_frame_bytes, false);
        state_.attached = true;
        state_.error.clear();
      } catch (const std::exception& e) {
        state_.error = e.what();
        return;
      }
    }
    try {
      auto image = std::make_shared<HikFrame>();
      uint64_t missed = 0;
      if (!memory_->read(*image, &missed)) {
        return;
      }
      state_.image = std::move(image);
      state_.missed += missed;
      ++state_.frames;
      state_.received = Clock::now();
      frequency_.tick();
      state_.fps = frequency_.get();
      state_.error.clear();
    } catch (const std::exception& e) {
      ++state_.invalid;
      state_.error = e.what();
    }
  }
  CameraSnapshot CameraMonitor::snapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return state_;
  }
}  // namespace pure::driver::test_ui
