#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "recording/auto_recorder.hpp"
#include "recording/mcap_writer.hpp"

namespace {
  using pure::common::recording::AutoRecorder;
  using pure::common::recording::ChannelDefinition;
  using pure::common::recording::McapWriter;
  using pure::common::recording::Options;

  void check(bool value, const std::string& message) {
    if (!value) {
      throw std::runtime_error(message);
    }
  }

  std::uint32_t crc32(const unsigned char* data, std::size_t size) {
    std::uint32_t crc = 0xFFFFFFFFU;
    for (std::size_t i = 0; i < size; ++i) {
      crc ^= data[i];
      for (int bit = 0; bit < 8; ++bit) {
        crc = (crc >> 1) ^ (0xEDB88320U & (0U - (crc & 1U)));
      }
    }
    return ~crc;
  }

  std::uint32_t u32(const unsigned char* data) {
    return static_cast<std::uint32_t>(data[0])
         | static_cast<std::uint32_t>(data[1]) << 8
         | static_cast<std::uint32_t>(data[2]) << 16
         | static_cast<std::uint32_t>(data[3]) << 24;
  }
  std::uint64_t u64(const unsigned char* data) {
    std::uint64_t value = 0;
    for (int i = 0; i < 8; ++i) {
      value |= static_cast<std::uint64_t>(data[i]) << (8 * i);
    }
    return value;
  }

  struct Message {
    std::string topic;
    std::string schema;
    std::string message_encoding;
    std::uint64_t log_time{0};
    std::string data;
    std::uint16_t channel{0};
  };

  struct Parsed {
    std::vector<Message> messages;
    std::vector<std::string> topics;
    std::vector<std::string> schemas;
    std::size_t message_records{0};
    bool data_end_crc_ok{false};
    bool footer_ok{false};
  };

  Parsed parseMcap(const std::filesystem::path& path) {
    std::ifstream file(path, std::ios::binary);
    check(static_cast<bool>(file), "cannot open test mcap");
    const std::vector<unsigned char> bytes(
        (std::istreambuf_iterator<char>(file)),
        std::istreambuf_iterator<char>());
    check(bytes.size() > 20, "mcap too small");
    const unsigned char magic[] = {0x89, 'M', 'C', 'A', 'P', 0x30, '\r', '\n'};
    check(std::memcmp(bytes.data(), magic, 8) == 0, "bad leading magic");
    check(std::memcmp(bytes.data() + bytes.size() - 8, magic, 8) == 0,
          "bad trailing magic");

    Parsed parsed;
    struct ChannelInfo {
      std::uint16_t id{0};
      std::uint16_t schema_id{0};
      std::string topic;
      std::string encoding;
    };
    std::vector<ChannelInfo> channels;
    std::vector<std::pair<std::uint16_t, std::string>> schemas;
    std::vector<std::string> schema_encodings;
    std::size_t offset = 8;
    bool saw_data_end = false;
    while (offset + 9 <= bytes.size()) {
      const auto opcode = bytes[offset];
      const auto length = u64(bytes.data() + offset + 1);
      const auto body = offset + 9;
      check(body + length <= bytes.size(), "truncated record");
      if (opcode == 0x0F) {
        check(!saw_data_end, "duplicate DataEnd");
        saw_data_end = true;
        const auto expected = crc32(bytes.data(), offset);
        parsed.data_end_crc_ok = u32(bytes.data() + body) == expected;
        check(length == 4, "bad DataEnd length");
      } else if (opcode == 0x02) {
        check(length == 20, "bad Footer length");
        const auto summary_start = u64(bytes.data() + body);
        const auto summary_offset_start = u64(bytes.data() + body + 8);
        const auto summary_crc = u32(bytes.data() + body + 16);
        parsed.footer_ok = summary_start == 0 && summary_offset_start == 0
                        && summary_crc == 0;
        offset = body + length;
        break;
      } else if (opcode == 0x03) {
        auto cursor = body;
        const auto id = static_cast<std::uint16_t>(bytes[cursor]
                                                   | (bytes[cursor + 1] << 8));
        cursor += 2;
        const auto name_len = u32(bytes.data() + cursor);
        cursor += 4;
        const std::string name(
            reinterpret_cast<const char*>(bytes.data() + cursor), name_len);
        cursor += name_len;
        const auto encoding_len = u32(bytes.data() + cursor);
        cursor += 4;
        const std::string encoding(
            reinterpret_cast<const char*>(bytes.data() + cursor), encoding_len);
        cursor += encoding_len;
        const auto data_len = u32(bytes.data() + cursor);
        cursor += 4 + data_len;
        check(cursor == body + length, "bad Schema length");
        schemas.emplace_back(id, name);
        schema_encodings.push_back(encoding);
        parsed.schemas.push_back(name);
      } else if (opcode == 0x04) {
        auto cursor = body;
        ChannelInfo channel;
        channel.id = static_cast<std::uint16_t>(bytes[cursor]
                                                | (bytes[cursor + 1] << 8));
        channel.schema_id = static_cast<std::uint16_t>(
            bytes[cursor + 2] | (bytes[cursor + 3] << 8));
        cursor += 4;
        const auto topic_len = u32(bytes.data() + cursor);
        cursor += 4;
        channel.topic.assign(
            reinterpret_cast<const char*>(bytes.data() + cursor), topic_len);
        cursor += topic_len;
        const auto encoding_len = u32(bytes.data() + cursor);
        cursor += 4;
        channel.encoding.assign(
            reinterpret_cast<const char*>(bytes.data() + cursor), encoding_len);
        cursor += encoding_len;
        const auto metadata_count = u32(bytes.data() + cursor);
        cursor += 4;
        for (std::uint32_t i = 0; i < metadata_count; ++i) {
          for (int field = 0; field < 2; ++field) {
            const auto length_value = u32(bytes.data() + cursor);
            cursor += 4 + length_value;
          }
        }
        check(cursor == body + length, "bad Channel length");
        channels.push_back(channel);
        parsed.topics.push_back(channel.topic);
      } else if (opcode == 0x05) {
        ++parsed.message_records;
        const auto channel_id = static_cast<std::uint16_t>(
            bytes[body] | (bytes[body + 1] << 8));
        const auto message_channel = std::find_if(
            channels.begin(), channels.end(),
            [&](const ChannelInfo& c) { return c.id == channel_id; });
        check(message_channel != channels.end(), "message channel missing");
        const auto schema = std::find_if(
            schemas.begin(), schemas.end(), [&](const auto& s) {
              return s.first == message_channel->schema_id;
            });
        check(schema != schemas.end(), "message schema missing");
        Message message;
        message.topic = message_channel->topic;
        message.schema = schema->second;
        message.message_encoding = message_channel->encoding;
        message.channel = channel_id;
        message.log_time = u64(bytes.data() + body + 6);
        message.data.assign(
            reinterpret_cast<const char*>(bytes.data() + body + 22),
            length - 22);
        parsed.messages.push_back(std::move(message));
      }
      offset = body + length;
    }
    check(saw_data_end, "missing DataEnd");
    check(parsed.footer_ok, "missing or invalid Footer");
    check(offset == bytes.size() - 8, "invalid trailing bytes");
    return parsed;
  }

  void testWriter(const std::filesystem::path& directory) {
    const auto path = directory / "writer.mcap";
    {
      McapWriter writer(path, "test", "unit-test");
      const auto schema = writer.addSchema("test.Message", "jsonschema",
                                           "{\"type\":\"object\"}");
      const auto channel = writer.addChannel(schema, "/test", "json");
      writer.writeMessage(channel, 7, 123456789ULL, "{\"value\":1}");
      writer.writeMessage(channel, 8, 223456789ULL, "{\"value\":2}");
      writer.close();
      check(writer.bytesWritten() == std::filesystem::file_size(path),
            "writer byte counter mismatch");
    }
    const auto parsed = parseMcap(path);
    check(parsed.data_end_crc_ok, "DataEnd CRC mismatch");
    check(parsed.footer_ok, "Footer fields invalid");
    check(parsed.message_records == 2, "message count mismatch");
    check(parsed.schemas.size() == 1 && parsed.schemas[0] == "test.Message",
          "schema missing");
    check(parsed.topics.size() == 1 && parsed.topics[0] == "/test",
          "channel topic missing");
    check(parsed.messages[0].log_time == 123456789ULL, "log time mismatch");
    check(parsed.messages[0].schema == "test.Message", "schema link mismatch");
    check(parsed.messages[1].data == "{\"value\":2}", "payload mismatch");
  }

  ChannelDefinition channel(const char* topic, bool pre_roll) {
    ChannelDefinition definition;
    definition.topic = topic;
    definition.schema_name = "test.Message";
    definition.schema_data = "{\"type\":\"object\"}";
    definition.pre_roll = pre_roll;
    return definition;
  }

  void testAutoRecorder(const std::filesystem::path& directory) {
    Options options;
    options.directory = directory;
    options.prefix = "auto";
    options.motion_speed_mps = 0.05;
    options.start_motion_s = 0.2;
    options.stationary_stop_s = 1.0;
    options.event_hold_s = 0.5;
    options.pre_roll_s = 1.0;
    options.max_file_bytes = 1024U * 1024U;
    options.queue_capacity = 1024;
    AutoRecorder recorder(options);
    const auto state = recorder.addChannel(channel("/state", true));
    const auto points = recorder.addChannel(channel("/points", false));
    const auto base = std::chrono::duration_cast<std::chrono::nanoseconds>(
                          std::chrono::steady_clock::now().time_since_epoch())
                          .count();
    auto stamp = [&](double seconds) {
      return base + static_cast<std::int64_t>(seconds * 1e9);
    };
    auto statePacket = [&](double seconds) {
      recorder.submit(state, stamp(seconds),
                      "{\"t\":" + std::to_string(seconds) + "}");
      recorder.reportMotion(stamp(seconds), 0.0);
    };

    for (int i = 0; i <= 9; ++i) {
      statePacket(i * 0.1);
      recorder.submit(points, stamp(i * 0.1), "{\"idle\":true}");
    }
    recorder.flush();
    check(!recorder.recording(), "stationary vehicle started recording");
    check(recorder.status().files == 0, "unexpected file while stationary");

    for (int i = 10; i <= 13; ++i) {
      recorder.submit(state, stamp(i * 0.1),
                      "{\"t\":" + std::to_string(i * 0.1) + "}");
      recorder.reportMotion(stamp(i * 0.1), 0.2);
      recorder.submit(points, stamp(i * 0.1), "{\"moving\":true}");
    }
    recorder.flush();
    check(recorder.recording(), "motion did not start recording");
    recorder.submit(points, stamp(1.35), "{\"moving\":true}");
    for (int i = 14; i <= 25; ++i) {
      statePacket(i * 0.1);
    }
    recorder.flush();
    check(!recorder.recording(), "stationary vehicle did not stop recording");
    const auto firstStatus = recorder.status();
    check(firstStatus.files == 1, "expected exactly one finished file");
    check(firstStatus.stops == 1 && firstStatus.starts == 1,
          "unexpected start/stop counts");

    recorder.markEvent(stamp(3.0));
    recorder.submit(state, stamp(3.0), "{\"event\":true}");
    recorder.reportMotion(stamp(3.0), 0.0);
    for (int i = 31; i <= 45; ++i) {
      statePacket(i * 0.1);
    }
    recorder.flush();
    check(!recorder.recording(), "event recording did not stop");
    for (int i = 50; i <= 54; ++i) {
      recorder.submit(state, stamp(i * 0.1),
                      "{\"t\":" + std::to_string(i * 0.1) + "}");
      recorder.reportMotion(stamp(i * 0.1), 0.0, 0.5);
    }
    recorder.flush();
    check(recorder.recording(),
          "in-place yaw rotation did not start recording");
    for (int i = 55; i <= 70; ++i) {
      statePacket(i * 0.1);
    }
    recorder.flush();
    check(!recorder.recording(), "yaw recording did not stop when still");
    recorder.close();
    check(recorder.status().files == 3, "expected three recording files");
    check(recorder.files().size() == 3, "file list size mismatch");

    const auto first = parseMcap(recorder.files()[0]);
    const auto second = parseMcap(recorder.files()[1]);
    const auto third = parseMcap(recorder.files()[2]);
    check(first.data_end_crc_ok && second.data_end_crc_ok,
          "auto recorder produced invalid CRC");
    check(first.footer_ok && second.footer_ok,
          "auto recorder produced invalid footer");
    std::size_t state_count = 0;
    std::size_t points_count = 0;
    std::string start_reason;
    std::string stop_reason;
    for (const auto& message : first.messages) {
      if (message.topic == "/state") {
        ++state_count;
      } else if (message.topic == "/points") {
        ++points_count;
      } else if (message.topic == "/pn/recording") {
        if (message.data.find("\"started\"") != std::string::npos) {
          start_reason = message.data;
        }
        if (message.data.find("\"stopped\"") != std::string::npos) {
          stop_reason = message.data;
        }
      }
    }
    check(state_count >= 8, "pre-roll state history missing");
    check(points_count > 0, "non-pre-roll points missing during recording");
    check(start_reason.find("motion") != std::string::npos,
          "first file did not start from motion");
    check(stop_reason.find("stationary") != std::string::npos,
          "first file did not stop from stationary");
    check(second.messages.size() >= 2, "event file empty");
    std::string second_start;
    for (const auto& message : second.messages) {
      if (message.topic == "/pn/recording"
          && message.data.find("\"started\"") != std::string::npos) {
        second_start = message.data;
      }
    }
    check(second_start.find("event") != std::string::npos,
          "second file did not start from event");
    std::string third_start;
    for (const auto& message : third.messages) {
      if (message.topic == "/pn/recording"
          && message.data.find("\"started\"") != std::string::npos) {
        third_start = message.data;
      }
    }
    check(third_start.find("motion") != std::string::npos,
          "third file did not start from yaw motion");
  }
}  // namespace

int main() {
  const auto directory = std::filesystem::temp_directory_path()
                       / ("pure-nav-recording-test-"
                          + std::to_string(::getpid()));
  try {
    std::filesystem::remove_all(directory);
    std::filesystem::create_directories(directory);
    testWriter(directory);
    testAutoRecorder(directory / "auto");
    std::filesystem::remove_all(directory);
    std::cout << "recording tests passed\n";
  } catch (const std::exception& error) {
    std::cerr << "recording test failed: " << error.what() << '\n';
    std::filesystem::remove_all(directory);
    return 1;
  }
  return 0;
}
