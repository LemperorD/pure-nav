#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace pure::driver {
  /** @brief RGB8 图像元数据；紧密排列，原点在左上，设备 ticks 不视为 ns。 */
  struct HikFrameInfo {
    uint64_t timestamp_ns{0};  ///< 主机取到图像时的单调时钟 ns。
    uint64_t device_ticks{0};  ///< SDK 设备时间戳，未做时钟同步或频率换算。
    uint64_t frame_number{0};  ///< SDK 帧号，允许设备回绕。
    uint32_t width{0};         ///< 图像列数。
    uint32_t height{0};        ///< 图像行数。
    uint32_t stride{0};        ///< 每行字节数，必须等于 width * 3。
    uint32_t data_size{0};     ///< 有效 RGB8 字节数，必须等于 stride * height。
  };
  /** @brief 进程内图像副本；vector 不存入共享内存。 */
  struct HikFrame {
    HikFrameInfo info;            ///< 帧尺寸和时间戳。
    std::vector<uint8_t> pixels;  ///< 按 RGB 顺序排列的像素。
    uint64_t sequence{0};         ///< 当前共享内存会话内的发布序号。
  };
  /**
   * @brief 带锁的最新完整图像共享缓冲；每个消费者具有独立游标。
   * @note 固定分配 max_bytes 字节像素区，只保存最新帧。flock 覆盖整帧复制，
   *       防止撕裂；创建者析构解除名称，消费者析构不影响生产者。
   *       生产者重启后须重新连接。所有进程须使用相同 ABI。
   */
  class HikSharedMemory {
  public:
    /** @brief 排他创建或连接；尺寸不符、空间不足、同名创建时抛异常。 */
    HikSharedMemory(std::string name, std::size_t max_bytes, bool create);
    ~HikSharedMemory();
    HikSharedMemory(const HikSharedMemory&) = delete;
    HikSharedMemory& operator=(const HikSharedMemory&) = delete;
    /** @brief 验证尺寸后发布 RGB8 数据；仅创建者可写，失败抛异常。 */
    void write(const HikFrameInfo& info, const uint8_t* pixels);
    /** @brief 读取最新帧；无新帧返回 false；missed 返回本连接跳过的发布数。 */
    bool read(HikFrame& frame, uint64_t* missed = nullptr);

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
  };
}  // namespace pure::driver
