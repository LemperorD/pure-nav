#include "nav_common/runtime/livox_input.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <limits>
#include <iostream>
#include <system_error>

#include "livox_driver/livox_types.hpp"
#include "shared_ring_buffer.hpp"

namespace pure::app {
namespace {
using Ring = common::SharedRingBuffer<driver::LivoxMessage>;
using Clock = std::chrono::steady_clock;
using core::Timestamp;

class LivoxInput {
 public:
  explicit LivoxInput(LivoxInputConfig c)
      : config_(std::move(c)), driver_(driver::loadLivoxConfig(config_.driver_config)),
        duration_(static_cast<Timestamp>(config_.scan_duration_ms * 1e6)) {
    if (!driver_.enable_point_cloud || !driver_.enable_imu)
      throw std::invalid_argument("SLAM requires Livox point_cloud and imu enabled");
  }

  NavigationInputStatus next(core::LocalizationInput& out) {
    const auto now = Clock::now();
    if (now >= status_due_) {
      status_due_ = now + std::chrono::seconds(5);
      std::clog << "[INFO] Livox input packets=" << packets_ << " imu=" << samples_
                << " scans=" << sequence_ << " rejected_scans=" << rejected_
                << " packet_gaps=" << gaps_ << " buffered_imu=" << imu_.size()
                << " waiting_scans=" << pending_.size() << '\n';
    }
    if (!ring_) {
      const auto now = Clock::now();
      if (now < retry_) return NavigationInputStatus::kWaiting;
      retry_ = now + std::chrono::milliseconds(100);
      try {
        ring_ = std::make_unique<Ring>(driver_.shm_name, driver_.shm_capacity, false);
      } catch (const std::system_error& e) {
        if (e.code().value() != ENOENT) throw;
        return NavigationInputStatus::kWaiting;
      } catch (const std::runtime_error& e) {
        // shm_open(O_EXCL) 与初始化之间，消费者可能短暂看到零长度文件。
        if (std::string(e.what()) != "shared ring size mismatch or not ready") throw;
        return NavigationInputStatus::kWaiting;
      }
    }
    // 有界取流，信号及调试发布不会被无限阻塞。
    driver::LivoxMessage message;
    for (unsigned i = 0; i < 512; ++i) {
      std::uint64_t missed = 0;
      if (!ring_->read(message, &missed)) break;
      if (missed) throw std::runtime_error("Livox shared memory overrun: lost "
          + std::to_string(missed) + " messages; increase shm_capacity or point_stride");
      if (message.kind == driver::LivoxMessageKind::kImuSample) addImu(message.imu);
      else if (message.kind == driver::LivoxMessageKind::kPointPacket) addPacket(message.packet);
      else throw std::runtime_error("unknown Livox shared memory message");
      if (ready(out)) return NavigationInputStatus::kScan;
    }
    return ready(out) ? NavigationInputStatus::kScan : NavigationInputStatus::kWaiting;
  }

 private:
  Timestamp stamp(std::uint64_t raw) {
    if (!anchored_) {
      origin_ = raw;
      anchor_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
          Clock::now().time_since_epoch()).count();
      anchored_ = true;
    }
    // 两路使用相同固定偏移，保留设备时间差，绝不按各自到达时间打戳。
    const long double mapped = static_cast<long double>(anchor_)
        + static_cast<long double>(raw) - static_cast<long double>(origin_);
    if (mapped < 0 || mapped > std::numeric_limits<Timestamp>::max())
      throw std::runtime_error("invalid Livox clock");
    return static_cast<Timestamp>(mapped);
  }

  void addImu(const driver::ImuSample& m) {
    ++samples_;
    core::ImuSample sample;
    sample.header.frame = core::Frame::kBase;
    sample.header.stamp_ns = stamp(m.timestamp_ns);
    sample.acceleration = core::Vec3d(m.acc_x, m.acc_y, m.acc_z);
    sample.angular_velocity = core::Vec3d(m.gyro_x, m.gyro_y, m.gyro_z);
    if (!sample.acceleration.allFinite() || !sample.angular_velocity.allFinite())
      throw std::runtime_error("non-finite Livox IMU sample");
    if (!imu_.empty() && sample.header.stamp_ns <= imu_.back().header.stamp_ns)
      throw std::runtime_error("Livox IMU clock regressed/duplicated; restart SLAM");
    imu_.push_back(sample);
    if (imu_.size() > 4096)
      throw std::runtime_error("Livox IMU history exceeded 4096: packets=" + std::to_string(packets_)
          + " rejected_scans=" + std::to_string(rejected_) + " packet_gaps=" + std::to_string(gaps_)
          + "; inspect driver point queue and packet continuity (IMU is still arriving)");
  }

  void addPacket(const driver::RawPacket& p) {
    ++packets_;
    if (have_packet_ && (p.handle != handle_ || p.time_type != time_type_))
      throw std::runtime_error("Livox device/time_type changed; restart SLAM");
    const auto start = stamp(p.timestamp_ns);
    if (have_packet_ && start <= last_packet_)
      throw std::runtime_error("Livox point clock regressed/duplicated; restart SLAM");
    if (!have_packet_) {
      handle_ = p.handle; time_type_ = p.time_type;
    }
    const auto size = driver::livoxPointSize(p.data_type);
    if (!size || p.data_type == driver::kDataTypeImu || p.dot_num == 0
        || static_cast<std::size_t>(p.dot_num) * size != p.data_len
        || p.data_len > driver::kLivoxMaxUdpPayload)
      throw std::runtime_error("invalid Livox point packet");
    driver::PointCloudFrame decoded;
    driver::decodePointPacket(p, decoded);
    // 协议 time_interval 为包内末点减首点（0.1us），间隔数为 dot_num-1。
    const std::uint64_t span = static_cast<std::uint64_t>(p.time_interval) * 100;
    const bool gap = have_packet_ &&
        (start - last_packet_end_ > config_.max_packet_gap_ms * 1e6
         || (p.frame_cnt == frame_cnt_ && p.udp_cnt != 0
             && static_cast<std::uint16_t>(p.udp_cnt - udp_cnt_) != 1));
    if (gap) ++gaps_;
    for (std::size_t i = 0; i < decoded.points.size(); ++i) {
      const auto t = start + static_cast<Timestamp>(p.dot_num > 1 ? span * i / (p.dot_num - 1) : 0);
      if (!have_scan_) {
        current_.header.frame = core::Frame::kLidar;
        current_.header.stamp_ns = t;
        current_.end_ns = t + duration_;
        current_.complete = true;
        have_scan_ = true;
      }
      if (t >= current_.end_ns) {
        pending_.push_back(std::move(current_));
        if (pending_.size() > 20)
          throw std::runtime_error("Livox IMU stalled: more than 20 scans waiting");
        current_ = {};
        current_.header.frame = core::Frame::kLidar;
        current_.header.stamp_ns = t;
        current_.end_ns = t + duration_;
        current_.complete = true;
      }
      if (gap) {
        current_.complete = false;
        if (!pending_.empty()) pending_.back().complete = false;
      }
      const auto& point = decoded.points[i];
      const core::Vec3f xyz(point.x, point.y, point.z);
      const double range = xyz.norm();
      // tag[5:4] 为回波置信类别；无效点仍占据其原采样时间。
      if (point_index_++ % config_.point_stride != 0 || (point.tag & 0x30) > 0x10
          || !xyz.allFinite() || range < config_.min_range_m || range > config_.max_range_m)
        continue;
      core::LidarPoint output;
      output.position = xyz; output.intensity = point.intensity;
      output.offset_ns = static_cast<std::uint32_t>(t - current_.header.stamp_ns);
      current_.points.push_back(output);
      if (current_.points.size() > 200000)
        throw std::runtime_error("Livox scan exceeds 200000 points");
    }
    last_packet_ = start;
    last_packet_end_ = start + static_cast<Timestamp>(span);
    frame_cnt_ = p.frame_cnt; udp_cnt_ = p.udp_cnt;
    have_packet_ = true;
  }

  bool ready(core::LocalizationInput& out) {
    while (!pending_.empty() && !imu_.empty()) {
      const auto& scan = pending_.front();
      const auto begin = delivered_ ? previous_end_ : scan.header.stamp_ns;
      if (imu_.back().header.stamp_ns < scan.end_ns) return false;
      if (!scan.complete || scan.points.size() < 5 || imu_.front().header.stamp_ns > begin) {
        if (delivered_ && imu_.front().header.stamp_ns > begin)
          throw std::runtime_error("Livox IMU no longer covers previous integration boundary");
        ++rejected_;
        pending_.pop_front(); // 启动时允许丢弃尚无 IMU 覆盖的首帧。
        continue;
      }
      auto first = std::upper_bound(imu_.begin(), imu_.end(), begin,
          [](Timestamp t, const auto& m) { return t < m.header.stamp_ns; });
      if (first != imu_.begin()) --first;
      auto last = std::lower_bound(first, imu_.end(), scan.end_ns,
          [](const auto& m, Timestamp t) { return m.header.stamp_ns < t; });
      out.imu.assign(first, std::next(last));
      for (std::size_t i = 1; i < out.imu.size(); ++i)
        if (out.imu[i].header.stamp_ns - out.imu[i-1].header.stamp_ns > config_.max_imu_gap_ms * 1e6)
          throw std::runtime_error("Livox IMU gap exceeds max_imu_gap_ms; restart after checking sensor/network");
      out.scan = std::move(pending_.front()); pending_.pop_front();
      out.scan.header.sequence = ++sequence_;
      out.scan.header.session = static_cast<std::uint64_t>(anchor_);
      previous_end_ = out.scan.end_ns; delivered_ = true;
      // 保留前一积分边界之前的最后一个样本及其后全部样本。
      while (imu_.size() > 1 && imu_[1].header.stamp_ns <= previous_end_) imu_.pop_front();
      return true;
    }
    // 没有点云时也限制初始化历史长度，保留约 2 秒。
    if (!delivered_ && pending_.empty() && imu_.size() > 800) imu_.pop_front();
    return false;
  }

  LivoxInputConfig config_;
  driver::LivoxConfig driver_;
  Timestamp duration_, anchor_{0}, last_packet_{0}, last_packet_end_{0}, previous_end_{0};
  std::uint64_t origin_{0}, sequence_{0}, point_index_{0};
  std::uint32_t handle_{0};
  std::uint8_t time_type_{0};
  std::uint8_t frame_cnt_{0};
  std::uint16_t udp_cnt_{0};
  bool anchored_{false}, have_packet_{false}, have_scan_{false}, delivered_{false};
  Clock::time_point retry_{};
  Clock::time_point status_due_{};
  std::uint64_t packets_{0}, samples_{0}, rejected_{0}, gaps_{0};
  std::unique_ptr<Ring> ring_;
  core::PointCloudMap current_;
  std::deque<core::PointCloudMap> pending_;
  std::deque<core::ImuSample> imu_;
};
} // namespace

NavigationBackendHandle makeLivoxInput(const LivoxInputConfig& config) {
  auto input = std::make_shared<LivoxInput>(config);
  NavigationBackendHandle backend(new NavigationBackend,
      [](NavigationBackend* value) { delete value; });
  backend->next = [input](core::LocalizationInput& out) { return input->next(out); };
  return backend;
}
} // namespace pure::app
