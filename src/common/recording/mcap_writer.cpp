#include "recording/mcap_writer.hpp"

#include <array>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace pure::common::recording {
  namespace {
    // MCAP 使用 IEEE 802.3 反射多项式，初始值 0xFFFFFFFF，最终结果按位取反。
    constexpr std::uint32_t kCrcPolynomial = 0xEDB88320U;
    constexpr std::array<std::uint8_t, 8> kMagic{0x89, 'M',  'C',  'A',
                                                 'P',  0x30, '\r', '\n'};

    void appendU16(std::string& out, std::uint16_t value) {
      out.push_back(static_cast<char>(value & 0xFF));
      out.push_back(static_cast<char>((value >> 8) & 0xFF));
    }
    void appendU32(std::string& out, std::uint32_t value) {
      for (int i = 0; i < 4; ++i) {
        out.push_back(static_cast<char>((value >> (8 * i)) & 0xFF));
      }
    }
    void appendU64(std::string& out, std::uint64_t value) {
      for (int i = 0; i < 8; ++i) {
        out.push_back(static_cast<char>((value >> (8 * i)) & 0xFF));
      }
    }
    void appendString(std::string& out, const std::string& value) {
      if (value.size() > std::numeric_limits<std::uint32_t>::max()) {
        throw std::invalid_argument("MCAP string is too long");
      }
      appendU32(out, static_cast<std::uint32_t>(value.size()));
      out.append(value);
    }
    std::uint32_t crc32Update(std::uint32_t crc, const unsigned char* data,
                              std::size_t size) {
      for (std::size_t i = 0; i < size; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit) {
          crc = (crc >> 1) ^ (kCrcPolynomial & (0U - (crc & 1U)));
        }
      }
      return crc;
    }
    std::string record(std::uint8_t opcode, const std::string& body) {
      std::string result;
      result.reserve(9 + body.size());
      result.push_back(static_cast<char>(opcode));
      appendU64(result, body.size());
      result.append(body);
      return result;
    }
  }  // namespace

  McapWriter::McapWriter(std::filesystem::path path, std::string profile,
                         std::string library)
      : path_(std::move(path)) {
    if (path_.empty()) {
      throw std::invalid_argument("MCAP path must not be empty");
    }
    if (!path_.parent_path().empty()) {
      std::filesystem::create_directories(path_.parent_path());
    }
    out_.open(path_, std::ios::binary | std::ios::trunc);
    if (!out_) {
      throw std::runtime_error("cannot open MCAP file: " + path_.string());
    }
    open_ = true;
    try {
      // 前置 magic 与 Header 也属于 DataEnd 校验的覆盖范围。
      writeRaw(kMagic.data(), kMagic.size(), true);
      std::string header;
      appendString(header, profile);
      appendString(header, library);
      writeRecord(0x01, header);
    } catch (...) {
      open_ = false;
      out_.close();
      throw;
    }
  }

  McapWriter::~McapWriter() {
    if (open_) {
      try {
        close();
      } catch (...) {
        // 析构不能覆盖调用方正在处理的异常；显式 close 可查询失败。
      }
    }
  }

  void McapWriter::writeRaw(const void* data, std::size_t size,
                            bool update_crc) {
    if (!open_) {
      throw std::logic_error("MCAP file is already closed");
    }
    if (!out_.write(static_cast<const char*>(data),
                    static_cast<std::streamsize>(size))) {
      throw std::runtime_error("MCAP write failed: " + path_.string());
    }
    if (update_crc) {
      crc_ = crc32Update(crc_, static_cast<const unsigned char*>(data), size);
    }
    bytes_ += size;
  }

  void McapWriter::writeRecord(std::uint8_t opcode, const std::string& body,
                               bool update_crc) {
    const auto bytes = record(opcode, body);
    writeRaw(bytes.data(), bytes.size(), update_crc);
  }

  std::uint16_t McapWriter::addSchema(const std::string& name,
                                      const std::string& encoding,
                                      const std::string& data) {
    if (!open_) {
      throw std::logic_error("MCAP file is already closed");
    }
    if (next_schema_ == 0) {
      throw std::overflow_error("MCAP schema id exhausted");
    }
    if (data.size() > std::numeric_limits<std::uint32_t>::max()) {
      throw std::invalid_argument("MCAP schema data is too long");
    }
    const auto id = next_schema_++;
    std::string body;
    appendU16(body, id);
    appendString(body, name);
    appendString(body, encoding);
    appendU32(body, static_cast<std::uint32_t>(data.size()));
    body.append(data);
    writeRecord(0x03, body);
    return id;
  }

  std::uint16_t McapWriter::addChannel(
      std::uint16_t schema_id, const std::string& topic,
      const std::string& message_encoding,
      const std::vector<std::pair<std::string, std::string>>& metadata) {
    if (!open_) {
      throw std::logic_error("MCAP file is already closed");
    }
    if (schema_id == 0) {
      throw std::invalid_argument("MCAP channel requires a schema");
    }
    if (next_channel_ == 0) {
      throw std::overflow_error("MCAP channel id exhausted");
    }
    if (metadata.size() > std::numeric_limits<std::uint32_t>::max()) {
      throw std::invalid_argument("MCAP channel metadata is too long");
    }
    const auto id = next_channel_++;
    std::string body;
    appendU16(body, id);
    appendU16(body, schema_id);
    appendString(body, topic);
    appendString(body, message_encoding);
    appendU32(body, static_cast<std::uint32_t>(metadata.size()));
    for (const auto& [key, value] : metadata) {
      appendString(body, key);
      appendString(body, value);
    }
    writeRecord(0x04, body);
    return id;
  }

  void McapWriter::writeMessage(std::uint16_t channel_id,
                                std::uint32_t sequence,
                                std::uint64_t log_time_ns,
                                const std::string& data) {
    if (channel_id == 0) {
      throw std::invalid_argument("MCAP message channel is invalid");
    }
    std::string body;
    body.reserve(22 + data.size());
    appendU16(body, channel_id);
    appendU32(body, sequence);
    appendU64(body, log_time_ns);
    appendU64(body, log_time_ns);
    body.append(data);
    writeRecord(0x05, body);
  }

  void McapWriter::close() {
    if (!open_) {
      return;
    }
    // DataEnd 记录本身不计入 data_section_crc；先保留此前全部字节的校验值。
    const auto data_crc = ~crc_;
    std::string data_end;
    appendU32(data_end, data_crc);
    try {
      writeRecord(0x0F, data_end, false);
      // 不写可选 Summary 和索引，读取方顺序扫描即可；Footer 用零偏移表示缺省。
      std::string footer;
      appendU64(footer, 0);
      appendU64(footer, 0);
      appendU32(footer, 0);
      writeRecord(0x02, footer, false);
      writeRaw(kMagic.data(), kMagic.size(), false);
      out_.flush();
      if (!out_) {
        throw std::runtime_error("MCAP flush failed: " + path_.string());
      }
      out_.close();
      if (out_.fail()) {
        throw std::runtime_error("MCAP close failed: " + path_.string());
      }
    } catch (...) {
      open_ = false;
      out_.close();
      throw;
    }
    open_ = false;
  }
}  // namespace pure::common::recording
