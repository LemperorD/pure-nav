#include "recording/auto_recorder.hpp"

#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <ctime>
#include <deque>
#include <iomanip>
#include <limits>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

#include "log/log.hpp"
#include "recording/mcap_writer.hpp"

namespace pure::common::recording {
  namespace {
    constexpr const char* kEventTopic = "/pn/recording";
    constexpr const char* kEventSchema = R"json({
      "title": "pure_nav.RecorderEvent",
      "type": "object",
      "properties": {
        "stamp_ns": {"type": "integer"},
        "event": {"type": "string"},
        "reason": {"type": "string"},
        "speed_mps": {"type": "number"},
        "yaw_rate_rps": {"type": "number"},
        "moving": {"type": "boolean"}
      },
      "required": ["stamp_ns", "event", "reason", "speed_mps",
                   "yaw_rate_rps", "moving"]
    })json";
    constexpr std::int64_t kNsPerSecond = 1000000000LL;

    std::string escapeJson(const std::string& value) {
      std::string out;
      out.reserve(value.size() + 8);
      for (const char c : value) {
        switch (c) {
          case '\\':
            out += "\\\\";
            break;
          case '"':
            out += "\\\"";
            break;
          case '\n':
            out += "\\n";
            break;
          case '\r':
            out += "\\r";
            break;
          case '\t':
            out += "\\t";
            break;
          default:
            if (static_cast<unsigned char>(c) < 0x20) {
              char buffer[8];
              std::snprintf(buffer, sizeof(buffer), "\\u%04x",
                            static_cast<unsigned char>(c));
              out += buffer;
            } else {
              out.push_back(c);
            }
            break;
        }
      }
      return out;
    }

    std::string timestampForFile() {
      const auto now = std::chrono::system_clock::now();
      const auto seconds = std::chrono::time_point_cast<std::chrono::seconds>(
          now);
      const auto millis = std::chrono::duration_cast<std::chrono::milliseconds>(
                              now - seconds)
                              .count();
      const std::time_t value = std::chrono::system_clock::to_time_t(now);
      std::tm local{};
      localtime_r(&value, &local);
      std::ostringstream out;
      out << std::put_time(&local, "%Y%m%d-%H%M%S") << '-' << std::setw(3)
          << std::setfill('0') << millis;
      return out.str();
    }

  }  // namespace

  void validateOptions(const Options& options) {
    if (options.prefix.empty()) {
      throw std::invalid_argument("recording prefix must not be empty");
    }
    if (!std::isfinite(options.motion_speed_mps) || options.motion_speed_mps < 0
        || !std::isfinite(options.start_motion_s) || options.start_motion_s < 0
        || !std::isfinite(options.stationary_stop_s)
        || options.stationary_stop_s <= 0
        || !std::isfinite(options.event_hold_s) || options.event_hold_s < 0
        || !std::isfinite(options.pre_roll_s) || options.pre_roll_s < 0
        || !std::isfinite(options.max_file_duration_s)
        || options.max_file_duration_s <= 0 || options.max_file_bytes < 1024
        || options.queue_capacity == 0) {
      throw std::invalid_argument("invalid recording trigger options");
    }
  }

  struct AutoRecorder::Impl {
    struct Packet {
      std::uint16_t channel{0};
      std::int64_t stamp_ns{0};
      std::string payload;
    };
    enum class CommandKind { kPacket, kMotion, kEvent, kStart, kStop };
    struct Command {
      CommandKind kind{CommandKind::kPacket};
      Packet packet;
      double speed_mps{0};
      double yaw_rate_rps{0};
      std::string reason;
    };
    struct ChannelState {
      ChannelDefinition definition;
    };

    explicit Impl(Options value) : options(std::move(value)) {
      validateOptions(options);
      const auto now_system = std::chrono::system_clock::now();
      const auto now_steady = std::chrono::steady_clock::now();
      wall_offset_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                           now_system.time_since_epoch())
                           .count()
                     - std::chrono::duration_cast<std::chrono::nanoseconds>(
                           now_steady.time_since_epoch())
                           .count();
      if (options.directory.empty()) {
        return;
      }
      std::error_code error;
      std::filesystem::create_directories(options.directory, error);
      if (error || !std::filesystem::is_directory(options.directory, error)) {
        state.error = "cannot create recording directory: "
                    + options.directory.string();
        PN_LOG_WARN("recording", state.error);
        return;
      }
      enabled = true;
      state.enabled = true;
      worker = std::thread([this] { run(); });
    }

    ~Impl() {
      close();
    }

    std::uint16_t addChannel(ChannelDefinition channel) {
      if (channel.topic.empty() || channel.schema_name.empty()
          || channel.schema_data.empty() || channel.schema_encoding.empty()
          || channel.message_encoding.empty()) {
        throw std::invalid_argument("incomplete recording channel definition");
      }
      std::lock_guard<std::mutex> lock(mutex);
      if (sealed) {
        throw std::logic_error(
            "recording channels must be added before submitting data");
      }
      if (channels.size() >= std::numeric_limits<std::uint16_t>::max()) {
        throw std::overflow_error("too many recording channels");
      }
      const auto id = static_cast<std::uint16_t>(channels.size());
      channels.push_back({std::move(channel)});
      return id;
    }

    bool enqueue(Command command) {
      if (!enabled) {
        dropped.fetch_add(1, std::memory_order_relaxed);
        return false;
      }
      {
        std::lock_guard<std::mutex> lock(mutex);
        if (closing) {
          dropped.fetch_add(1, std::memory_order_relaxed);
          return false;
        }
        if (commands.size() >= options.queue_capacity) {
          dropped.fetch_add(1, std::memory_order_relaxed);
          return false;
        }
        sealed = true;
        commands.push_back(std::move(command));
        ++submitted;
      }
      condition.notify_one();
      return true;
    }

    void submit(std::uint16_t channel, std::int64_t stamp_ns,
                std::string payload) {
      if (!enabled) {
        dropped.fetch_add(1, std::memory_order_relaxed);
        return;
      }
      {
        std::lock_guard<std::mutex> lock(mutex);
        if (channel >= channels.size()) {
          dropped.fetch_add(1, std::memory_order_relaxed);
          return;
        }
        // 预录通道在空闲时保留历史；其余通道在空闲期直接丢弃，避免无效序列化。
        if (!recording.load(std::memory_order_relaxed)
            && !channels[channel].definition.pre_roll) {
          dropped.fetch_add(1, std::memory_order_relaxed);
          return;
        }
      }
      Command command;
      command.kind = CommandKind::kPacket;
      command.packet = {channel, stamp_ns, std::move(payload)};
      enqueue(std::move(command));
    }

    void reportMotion(std::int64_t stamp_ns, double speed_mps,
                      double yaw_rate_rps) {
      Command command;
      command.kind = CommandKind::kMotion;
      command.packet.stamp_ns = stamp_ns;
      command.speed_mps = std::isfinite(speed_mps) ? speed_mps : 0;
      command.yaw_rate_rps = std::isfinite(yaw_rate_rps) ? yaw_rate_rps : 0;
      enqueue(std::move(command));
    }

    void markEvent(std::int64_t stamp_ns) {
      Command command;
      command.kind = CommandKind::kEvent;
      command.packet.stamp_ns = stamp_ns;
      enqueue(std::move(command));
    }

    void requestStart(std::int64_t stamp_ns, std::string reason) {
      Command command;
      command.kind = CommandKind::kStart;
      command.packet.stamp_ns = stamp_ns;
      command.reason = std::move(reason);
      enqueue(std::move(command));
    }

    void requestStop(std::int64_t stamp_ns, std::string reason) {
      Command command;
      command.kind = CommandKind::kStop;
      command.packet.stamp_ns = stamp_ns;
      command.reason = std::move(reason);
      enqueue(std::move(command));
    }

    void flush() {
      if (!enabled) {
        return;
      }
      std::unique_lock<std::mutex> lock(mutex);
      const auto target = submitted;
      processed_condition.wait(
          lock, [&] { return processed >= target || worker_finished; });
    }

    void close() {
      {
        std::lock_guard<std::mutex> lock(mutex);
        if (closing) {
          return;
        }
        closing = true;
      }
      condition.notify_one();
      if (worker.joinable()) {
        worker.join();
      }
      pre_roll.clear();
      pre_roll_bytes = 0;
    }

    void run() {
      for (;;) {
        Command command;
        {
          std::unique_lock<std::mutex> lock(mutex);
          condition.wait(lock, [&] { return !commands.empty() || closing; });
          if (commands.empty() && closing) {
            break;
          }
          command = std::move(commands.front());
          commands.pop_front();
        }
        try {
          handle(command);
        } catch (const std::exception& error) {
          handleFailure(error.what());
        }
        {
          std::lock_guard<std::mutex> lock(mutex);
          ++processed;
        }
        processed_condition.notify_all();
      }
      try {
        finishAll("closed");
      } catch (const std::exception& error) {
        handleFailure(error.what());
      }
      std::lock_guard<std::mutex> lock(mutex);
      worker_finished = true;
      processed_condition.notify_all();
    }

    void handle(const Command& command) {
      switch (command.kind) {
        case CommandKind::kPacket:
          handlePacket(command.packet);
          break;
        case CommandKind::kMotion:
          handleMotion(command.packet.stamp_ns, command.speed_mps,
                       command.yaw_rate_rps);
          break;
        case CommandKind::kEvent:
          handleEvent(command.packet.stamp_ns);
          break;
        case CommandKind::kStart:
          startRecording(command.packet.stamp_ns, command.reason);
          break;
        case CommandKind::kStop:
          stopRecording(command.packet.stamp_ns, command.reason);
          break;
      }
    }

    void handlePacket(const Packet& packet) {
      if (!recording.load(std::memory_order_relaxed)) {
        if (!channels[packet.channel].definition.pre_roll
            || options.pre_roll_s <= 0) {
          return;
        }
        pre_roll.push_back(packet);
        pre_roll_bytes += packet.payload.size();
        const auto keep_after = packet.stamp_ns
                              - static_cast<std::int64_t>(options.pre_roll_s
                                                          * kNsPerSecond);
        while (!pre_roll.empty() && pre_roll.front().stamp_ns < keep_after) {
          pre_roll_bytes -= pre_roll.front().payload.size();
          pre_roll.pop_front();
        }
        // 预录同时按包数和字节数封顶，避免异常时间戳或超大消息无限占用内存。
        while (pre_roll.size() > 2048 || pre_roll_bytes > 8U * 1024U * 1024U) {
          pre_roll_bytes -= pre_roll.front().payload.size();
          pre_roll.pop_front();
        }
        return;
      }
      writePacket(packet);
    }

    void handleMotion(std::int64_t stamp_ns, double speed_mps,
                      double yaw_rate_rps) {
      const bool moving = speed_mps >= options.motion_speed_mps
                       || std::abs(yaw_rate_rps) >= options.motion_yaw_rate_rps;
      {
        std::lock_guard<std::mutex> lock(status_mutex);
        state.last_speed_mps = speed_mps;
        state.last_yaw_rate_rps = yaw_rate_rps;
        state.last_stamp_ns = stamp_ns;
        state.moving = moving;
      }
      if (moving) {
        if (moving_since == 0) {
          moving_since = stamp_ns;
        }
        stationary_since = 0;
        if (!recording.load(std::memory_order_relaxed)
            && stamp_ns - moving_since >= static_cast<std::int64_t>(
                   options.start_motion_s * kNsPerSecond)) {
          startRecording(stamp_ns, "motion");
        }
        return;
      }
      moving_since = 0;
      if (!recording.load(std::memory_order_relaxed)) {
        return;
      }
      if (stationary_since == 0) {
        stationary_since = stamp_ns;
      }
      const bool stationary_long_enough =
          stamp_ns - stationary_since >= static_cast<std::int64_t>(
              options.stationary_stop_s * kNsPerSecond);
      const bool event_hold_elapsed =
          last_event_stamp == 0
          || stamp_ns - last_event_stamp >= static_cast<std::int64_t>(
                 options.event_hold_s * kNsPerSecond);
      if (stationary_long_enough && event_hold_elapsed) {
        stopRecording(stamp_ns, "stationary");
      }
    }

    void handleEvent(std::int64_t stamp_ns) {
      last_event_stamp = stamp_ns;
      if (!recording.load(std::memory_order_relaxed)) {
        startRecording(stamp_ns, "event");
      }
    }

    void startRecording(std::int64_t stamp_ns, const std::string& reason) {
      if (recording.load(std::memory_order_relaxed)) {
        return;
      }
      if (!openFile(stamp_ns)) {
        return;
      }
      recording.store(true, std::memory_order_relaxed);
      stationary_since = 0;
      last_event_stamp = stamp_ns;
      {
        std::lock_guard<std::mutex> lock(status_mutex);
        state.recording = true;
        state.last_reason = reason;
        ++state.starts;
      }
      // 预录按时间排序后补写，让开始事件之前的上下文仍可按时间轴读取。
      std::stable_sort(pre_roll.begin(), pre_roll.end(),
                       [](const Packet& a, const Packet& b) {
                         return a.stamp_ns < b.stamp_ns;
                       });
      for (const auto& packet : pre_roll) {
        writePacket(packet);
      }
      pre_roll.clear();
      pre_roll_bytes = 0;
      writeEvent(stamp_ns, "started", reason);
    }

    void stopRecording(std::int64_t stamp_ns, const std::string& reason) {
      if (!recording.load(std::memory_order_relaxed)) {
        return;
      }
      writeEvent(stamp_ns, "stopped", reason);
      finishFile();
      recording.store(false, std::memory_order_relaxed);
      {
        std::lock_guard<std::mutex> lock(status_mutex);
        state.recording = false;
        state.last_reason = reason;
        ++state.stops;
      }
      stationary_since = 0;
      moving_since = 0;
      pre_roll.clear();
      pre_roll_bytes = 0;
    }

    void finishAll(const std::string& reason) {
      if (recording.load(std::memory_order_relaxed)) {
        stopRecording(state.last_stamp_ns, reason);
      }
      finishFile();
    }

    bool openFile(std::int64_t stamp_ns) {
      try {
        const auto filename = options.prefix + "-" + timestampForFile() + "-"
                            + std::to_string(::getpid()) + "-"
                            + std::to_string(file_index++) + ".mcap";
        const auto path = options.directory / filename;
        writer = std::make_unique<McapWriter>(path, "pure_nav",
                                              "pure-nav-recorder");
        file_topic_channels.clear();
        file_topic_channels.reserve(channels.size());
        sequences.assign(channels.size(), 0);
        // 每个主题登记独立 Schema，避免把不同消息定义误合并；同文件内复用
        // 同一 Schema 的优化不影响读取，当前实现优先保持定义与通道一一对应。
        for (const auto& channel : channels) {
          const auto schema_id = writer->addSchema(
              channel.definition.schema_name,
              channel.definition.schema_encoding,
              channel.definition.schema_data);
          file_topic_channels.push_back(
              writer->addChannel(schema_id, channel.definition.topic,
                                 channel.definition.message_encoding));
        }
        const auto event_schema = writer->addSchema("pure_nav.RecorderEvent",
                                                    "jsonschema", kEventSchema);
        event_channel = writer->addChannel(event_schema, kEventTopic, "json");
        event_sequence = 0;
        file_first_stamp = stamp_ns;
        file_messages = 0;
        current_file = path;
        {
          std::lock_guard<std::mutex> lock(status_mutex);
          state.current_file = path.string();
        }
        return true;
      } catch (const std::exception& error) {
        handleFailure(error.what());
        writer.reset();
        recording.store(false, std::memory_order_relaxed);
        return false;
      }
    }

    void finishFile() {
      if (!writer) {
        current_file.clear();
        return;
      }
      writer->close();
      const auto bytes = writer->bytesWritten();
      std::lock_guard<std::mutex> lock(status_mutex);
      ++state.files;
      completed_files.push_back(current_file);
      state.bytes += bytes;
      state.current_file.clear();
      writer.reset();
      file_messages = 0;
      file_first_stamp = 0;
      current_file.clear();
    }

    void rotateFile(std::int64_t stamp_ns, const std::string& reason) {
      writeEvent(stamp_ns, "rotated", reason);
      {
        std::lock_guard<std::mutex> lock(status_mutex);
        ++state.rotations;
      }
      if (writer) {
        writer->close();
        const auto bytes = writer->bytesWritten();
        std::lock_guard<std::mutex> lock(status_mutex);
        ++state.files;
        completed_files.push_back(current_file);
        state.bytes += bytes;
        state.current_file.clear();
        writer.reset();
      }
      file_messages = 0;
      file_first_stamp = 0;
      current_file.clear();
      if (!openFile(stamp_ns)) {
        recording.store(false, std::memory_order_relaxed);
        std::lock_guard<std::mutex> lock(status_mutex);
        state.recording = false;
        return;
      }
      writeEvent(stamp_ns, "started", "rotation");
    }

    void writePacket(const Packet& packet) {
      if (!writer || !recording.load(std::memory_order_relaxed)) {
        return;
      }
      const auto now_bytes = writer->bytesWritten();
      const bool too_large = options.max_file_bytes > 0
                          && now_bytes + packet.payload.size()
                                 > options.max_file_bytes;
      const bool too_long = file_messages > 0
                         && packet.stamp_ns - file_first_stamp
                                >= static_cast<std::int64_t>(
                                    options.max_file_duration_s * kNsPerSecond);
      if (file_messages > 0 && (too_large || too_long)) {
        rotateFile(packet.stamp_ns, too_large ? "file_bytes" : "duration");
        if (!recording.load(std::memory_order_relaxed) || !writer) {
          return;
        }
      }
      if (file_messages == 0) {
        file_first_stamp = packet.stamp_ns;
      }
      const auto channel = file_topic_channels.at(packet.channel);
      writer->writeMessage(channel, sequences.at(packet.channel)++,
                           toLogTime(packet.stamp_ns), packet.payload);
      ++file_messages;
      std::lock_guard<std::mutex> lock(status_mutex);
      ++state.packets;
      if (packet.stamp_ns > state.last_stamp_ns) {
        state.last_stamp_ns = packet.stamp_ns;
      }
    }

    void writeEvent(std::int64_t stamp_ns, const std::string& event,
                    const std::string& reason) {
      if (!writer) {
        return;
      }
      double speed = 0;
      double yaw_rate = 0;
      bool moving = false;
      {
        std::lock_guard<std::mutex> lock(status_mutex);
        speed = state.last_speed_mps;
        yaw_rate = state.last_yaw_rate_rps;
        moving = state.moving;
      }
      std::ostringstream body;
      body << "{\"stamp_ns\":" << stamp_ns << ",\"event\":\""
           << escapeJson(event) << "\",\"reason\":\"" << escapeJson(reason)
           << "\",\"speed_mps\":";
      if (std::isfinite(speed)) {
        body << speed;
      } else {
        body << 0;
      }
      body << ",\"yaw_rate_rps\":";
      if (std::isfinite(yaw_rate)) {
        body << yaw_rate;
      } else {
        body << 0;
      }
      body << ",\"moving\":" << (moving ? "true" : "false") << '}';
      writer->writeMessage(event_channel, event_sequence++, toLogTime(stamp_ns),
                           body.str());
      ++file_messages;
      std::lock_guard<std::mutex> lock(status_mutex);
      ++state.packets;
      if (stamp_ns > state.last_stamp_ns) {
        state.last_stamp_ns = stamp_ns;
      }
    }

    std::uint64_t toLogTime(std::int64_t stamp_ns) const {
      const auto value = stamp_ns + wall_offset_ns;
      return value > 0 ? static_cast<std::uint64_t>(value) : 0;
    }

    void handleFailure(const std::string& message) {
      PN_LOG_ERROR("recording", "auto recorder failed: ", message);
      {
        std::lock_guard<std::mutex> lock(status_mutex);
        state.error = message;
        state.recording = false;
      }
      recording.store(false, std::memory_order_relaxed);
      if (writer) {
        try {
          writer->close();
          const auto bytes = writer->bytesWritten();
          std::lock_guard<std::mutex> lock(status_mutex);
          ++state.files;
          completed_files.push_back(current_file);
          state.bytes += bytes;
          state.current_file.clear();
        } catch (...) {
        }
        writer.reset();
        current_file.clear();
        file_messages = 0;
      }
    }

    Status snapshot() const {
      std::lock_guard<std::mutex> lock(status_mutex);
      auto result = state;
      result.enabled = enabled;
      result.recording = recording.load(std::memory_order_relaxed);
      result.dropped = dropped.load(std::memory_order_relaxed);
      return result;
    }

    Options options;
    bool enabled{false};
    std::int64_t wall_offset_ns{0};
    mutable std::mutex mutex;
    std::condition_variable condition;
    std::condition_variable processed_condition;
    std::deque<Command> commands;
    std::vector<ChannelState> channels;
    bool sealed{false};
    bool closing{false};
    bool worker_finished{false};
    std::uint64_t submitted{0};
    std::uint64_t processed{0};
    std::atomic<std::uint64_t> dropped{0};
    std::thread worker;

    mutable std::mutex status_mutex;
    Status state;
    std::vector<std::filesystem::path> completed_files;
    std::atomic<bool> recording{false};

    std::unique_ptr<McapWriter> writer;
    std::vector<std::uint16_t> file_topic_channels;
    std::vector<std::uint32_t> sequences;
    std::uint16_t event_channel{0};
    std::uint32_t event_sequence{0};
    std::deque<Packet> pre_roll;
    std::size_t pre_roll_bytes{0};
    std::int64_t moving_since{0};
    std::int64_t stationary_since{0};
    std::int64_t last_event_stamp{0};
    std::int64_t file_first_stamp{0};
    std::uint64_t file_messages{0};
    std::uint64_t file_index{0};
    std::filesystem::path current_file;
  };

  AutoRecorder::AutoRecorder(Options options)
      : options_(std::move(options)), impl_(std::make_unique<Impl>(options_)) {
    // Impl 内保存独立配置副本；公开的 options() 返回调用方原始值。
  }

  AutoRecorder::~AutoRecorder() {
    if (impl_) {
      impl_->close();
    }
  }

  std::uint16_t AutoRecorder::addChannel(ChannelDefinition channel) {
    return impl_->addChannel(std::move(channel));
  }

  void AutoRecorder::submit(std::uint16_t channel, std::int64_t stamp_ns,
                            std::string payload) {
    impl_->submit(channel, stamp_ns, std::move(payload));
  }

  void AutoRecorder::reportMotion(std::int64_t stamp_ns, double speed_mps,
                                  double yaw_rate_rps) {
    impl_->reportMotion(stamp_ns, speed_mps, yaw_rate_rps);
  }

  void AutoRecorder::markEvent(std::int64_t stamp_ns) {
    impl_->markEvent(stamp_ns);
  }

  void AutoRecorder::requestStart(std::int64_t stamp_ns, std::string reason) {
    impl_->requestStart(stamp_ns, std::move(reason));
  }

  void AutoRecorder::requestStop(std::int64_t stamp_ns, std::string reason) {
    impl_->requestStop(stamp_ns, std::move(reason));
  }

  void AutoRecorder::flush() {
    impl_->flush();
  }

  void AutoRecorder::close() {
    impl_->close();
  }

  bool AutoRecorder::enabled() const noexcept {
    return impl_->enabled;
  }

  bool AutoRecorder::recording() const {
    return impl_->recording.load(std::memory_order_relaxed);
  }

  Status AutoRecorder::status() const {
    return impl_->snapshot();
  }

  std::vector<std::filesystem::path> AutoRecorder::files() const {
    std::lock_guard<std::mutex> lock(impl_->status_mutex);
    return impl_->completed_files;
  }
}  // namespace pure::common::recording
