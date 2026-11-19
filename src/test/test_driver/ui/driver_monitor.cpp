#include "driver_monitor.hpp"

#include <cmath>

namespace pure::driver::test_ui {
  namespace {
    constexpr std::size_t kMaxPoints = 200000;

    bool finite(const ImuSample& imu) {
      return std::isfinite(imu.acc_x) && std::isfinite(imu.acc_y)
          && std::isfinite(imu.acc_z) && std::isfinite(imu.gyro_x)
          && std::isfinite(imu.gyro_y) && std::isfinite(imu.gyro_z);
    }
  }  // namespace

  DriverMonitor::DriverMonitor(const LivoxConfig& config) : config_(config) {
  }

  void DriverMonitor::poll() {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = Clock::now();
    if (!ring_) {
      if (now < retry_) {
        return;
      }
      retry_ = now + std::chrono::milliseconds(500);
      try {
        ring_ = std::make_unique<common::SharedRingBuffer<LivoxMessage>>(
            config_.shm_name, config_.shm_capacity, false);
        state_.attached = true;
        state_.error.clear();
      } catch (const std::exception& e) {
        state_.error = e.what();
        return;
      }
    }

    // 限制单次持锁时间，防止持续写入让 UI 无法取得快照。
    for (std::size_t i = 0; i < 512; ++i) {
      LivoxMessage message;
      uint64_t missed = 0;
      if (!ring_->read(message, &missed)) {
        break;
      }
      state_.missed += missed;
      if (missed != 0) {
        // 环覆盖后不能把缺口前后的包当成连续的一帧。
        assembler_.reset();
      }
      ++state_.messages;
      consume(message, now);
    }
  }

  void DriverMonitor::consume(const LivoxMessage& message,
                              Clock::time_point now) {
    if (message.kind == LivoxMessageKind::kPointPacket) {
      consumePoint(message.packet, now);
    } else if (message.kind == LivoxMessageKind::kImuSample) {
      if (!finite(message.imu)) {
        ++state_.invalid;
        return;
      }
      if (state_.samples
          && message.imu.timestamp_ns < state_.imu.timestamp_ns) {
        ++state_.time_rewinds;
        state_.history.clear();
      }
      ++state_.samples;
      state_.imu = message.imu;
      state_.last_imu = now;
      state_.history.push_back(message.imu);
      if (state_.history.size() > 1000) {
        state_.history.pop_front();
      }
    } else {
      ++state_.invalid;
    }
  }

  void DriverMonitor::consumePoint(const RawPacket& packet,
                                   Clock::time_point now) {
    const auto size = livoxPointSize(packet.data_type);
    if (!size || packet.data_type == kDataTypeImu || !packet.dot_num
        || packet.data_len > sizeof(packet.payload)
        || static_cast<std::size_t>(packet.dot_num) * size != packet.data_len) {
      ++state_.invalid;
      assembler_.reset();
      return;
    }
    if (state_.packets
        && (packet.handle != state_.handle
            || packet.timestamp_ns < state_.point_stamp_ns)) {
      assembler_.reset();
      if (packet.handle == state_.handle) {
        ++state_.time_rewinds;
      }
    }
    // 无帧边界的异常流必须有内存上限。
    if (assembler_.currentPointNum() + packet.dot_num > kMaxPoints) {
      assembler_.reset();
      ++state_.invalid;
    }
    state_.handle = packet.handle;
    state_.point_stamp_ns = packet.timestamp_ns;
    state_.time_type = packet.time_type;
    state_.last_point = now;
    ++state_.packets;
    PointCloudFrame frame;
    if (assembler_.push(packet, frame)) {
      state_.cloud = std::move(frame);
      ++state_.frames;
    } else if (state_.frames == 0) {
      // 首帧尚未结束时也显示数据，不依赖雷达是否持续改变 frame_cnt。
      state_.cloud.clear();
      decodePointPacket(packet, state_.cloud);
    }
  }

  MonitorSnapshot DriverMonitor::snapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return state_;
  }
}  // namespace pure::driver::test_ui
