#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>
#include <utility>
#include <vector>

namespace pure::common::recording {
  /**
   * @brief 最小 MCAP 写入器，只写由 Schema、Channel 和 Message 构成的数据段。
   * @note 不写 Summary 与索引，读取方顺序扫描数据段即可得到全部消息；文件
   *       以标准 MCAP magic、Header、DataEnd、Footer 收尾，可由 Foxglove 打开。
   *       当前实现用于低依赖调试录包，不支持 Chunk 压缩、附件和元数据记录。
   */
  class McapWriter {
  public:
    /**
     * @brief 创建并初始化目标 MCAP 文件。
     * @param[in] path 输出文件路径，父目录不存在时自动创建。
     * @param[in] profile Header 中的 profile 标识，可为空。
     * @param[in] library Header 中的写入器名称。
     * @throws std::exception 目录、文件或初始字节写入失败。
     */
    McapWriter(std::filesystem::path path, std::string profile = {},
               std::string library = "pure-nav");
    /// @brief 尽力完成文件收尾；已显式 close 或收尾失败时不抛异常。
    ~McapWriter();
    McapWriter(const McapWriter&) = delete;
    McapWriter& operator=(const McapWriter&) = delete;

    /**
     * @brief 写入一个 Schema 记录，返回本文件内唯一标识。
     * @param[in] name Schema 名称，例如 foxglove.PointCloud。
     * @param[in] encoding Schema 编码，例如 jsonschema。
     * @param[in] data 编码后的 Schema 内容。
     * @return 非零 Schema 标识，供 Channel 引用。
     * @throws std::exception 文件写入失败或标识耗尽。
     */
    std::uint16_t addSchema(const std::string& name,
                            const std::string& encoding,
                            const std::string& data);
    /**
     * @brief 写入一个引用既有 Schema 的 Channel 记录。
     * @param[in] schema_id 先前 addSchema 返回的非零标识。
     * @param[in] topic 逻辑主题名称。
     * @param[in] message_encoding Message 数据编码，例如 json。
     * @param[in] metadata 可选的键值对元数据。
     * @return 非零 Channel 标识，供 writeMessage 引用。
     * @throws std::exception 参数无效或文件写入失败。
     */
    std::uint16_t addChannel(
        std::uint16_t schema_id, const std::string& topic,
        const std::string& message_encoding,
        const std::vector<std::pair<std::string, std::string>>& metadata = {});
    /**
     * @brief 追加一条消息，日志时间与发布时间取同一值。
     * @param[in] channel_id 先前 addChannel 返回的标识。
     * @param[in] sequence 该通路的会话内序号，由调用方维护。
     * @param[in] log_time_ns 消息时间，纳秒。
     * @param[in] data 已编码的消息字节。
     * @throws std::exception 通道无效、文件已关闭或写入失败。
     */
    void writeMessage(std::uint16_t channel_id, std::uint32_t sequence,
                      std::uint64_t log_time_ns, const std::string& data);
    /**
     * @brief 写入 DataEnd 与 Footer 并关闭文件，可重复调用。
     * @throws std::exception 收尾写入或关闭失败；失败状态会保留供查询。
     */
    void close();
    /// @brief 文件是否仍可写入；close 后为 false。
    bool isOpen() const noexcept {
      return open_;
    }
    /// @brief 已成功写入文件的字节数，用于轮转判断。
    std::uint64_t bytesWritten() const noexcept {
      return bytes_;
    }
    /// @brief 输出文件路径。
    const std::filesystem::path& path() const noexcept {
      return path_;
    }

  private:
    void writeRaw(const void* data, std::size_t size, bool update_crc);
    void writeRecord(std::uint8_t opcode, const std::string& body,
                     bool update_crc = true);
    std::filesystem::path path_;
    std::ofstream out_;
    std::uint32_t crc_{0xFFFFFFFFU};
    std::uint64_t bytes_{0};
    std::uint16_t next_schema_{1};
    std::uint16_t next_channel_{1};
    bool open_{false};
  };
}  // namespace pure::common::recording
