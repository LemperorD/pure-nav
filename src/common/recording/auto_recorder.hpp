#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace pure::common::recording {
  /// @brief 一个可录制主题的数据格式与 Schema 定义。
  struct ChannelDefinition {
    std::string topic;        ///< MCAP 主题名。
    std::string schema_name;  ///< Schema 名称，例如 pure_nav.NavigationState。
    std::string schema_encoding{"jsonschema"};  ///< Schema 编码。
    std::string message_encoding{"json"};       ///< 消息编码。
    std::string schema_data;                    ///< 编码后的 Schema 文本。
    bool pre_roll{true};  ///< 空闲时是否保留在开始录制前的内存缓冲中。
  };

  /// @brief 自动录包配置；所有时间阈值使用消息时间，支持确定性仿真回放。
  struct Options {
    std::filesystem::path directory;    ///< 输出目录；为空表示禁用录制。
    std::string prefix{"pure_nav"};     ///< 输出文件名前缀。
    double motion_speed_mps{0.05};      ///< 判定车辆运动的水平速度门限，m/s。
    double motion_yaw_rate_rps{0.1};    ///< 原地旋转的偏航角速度门限，rad/s。
    double start_motion_s{0.3};         ///< 超过速度门限持续多久后开始录制。
    double stationary_stop_s{10.0};     ///< 持续静止多久后自动停止录制。
    double event_hold_s{5.0};           ///< 重要事件后至少保持录制的时间。
    double pre_roll_s{2.0};             ///< 开始录制前保留的内存历史长度。
    double max_file_duration_s{600.0};  ///< 单个文件的最长时间。
    std::size_t max_file_bytes{256U * 1024U * 1024U};  ///< 单文件大小上限。
    std::size_t queue_capacity{4096};  ///< 异步写入队列容量，满时丢弃新包。
  };

  /**
   * @brief 校验录制配置的数值范围和前缀。
   * @param[in] options 待检查配置。
   * @throws std::invalid_argument
   * 前缀为空、门限非有限、停止时长非正或队列为零。
   */
  void validateOptions(const Options& options);

  /// @brief 录制器状态快照，用于界面、日志和测试检查。
  struct Status {
    bool enabled{false};
    bool recording{false};
    bool moving{false};
    std::uint64_t files{0};      ///< 已完成的 MCAP 文件数。
    std::uint64_t packets{0};    ///< 已写入的消息数。
    std::uint64_t dropped{0};    ///< 队列满或禁用时丢弃的消息数。
    std::uint64_t bytes{0};      ///< 当前文件和已完成文件累计写入量。
    std::uint64_t starts{0};     ///< 自动/手动开始次数。
    std::uint64_t stops{0};      ///< 自动/手动停止次数。
    std::uint64_t rotations{0};  ///< 达到大小或时长上限后的轮转次数。
    double last_speed_mps{0};
    double last_yaw_rate_rps{0};
    std::int64_t last_stamp_ns{0};
    std::string current_file;
    std::string last_reason;
    std::string error;
  };

  /**
   * @brief 自动触发并异步写入 MCAP 的调试录包器。
   * @note
   * - 运动超过门限并保持 start_motion_s 后开始，静止超过 stationary_stop_s
   *   且没有新事件后停止；重要事件可单独触发或延长录制；
   * - 写盘由独立工作线程完成，接口不会等待磁盘；队列满时丢弃新包并计数；
   * - 消息时间来自调用方的单调时钟纳秒，录制文件中的 log_time 会统一加上
   *   构造时的墙钟偏移，以便 Foxglove 按时间轴显示；
   * - 开始录制时先补写 pre_roll_s 内标记为 pre_roll 的主题，再写当前消息。
   */
  class AutoRecorder {
  public:
    /**
     * @brief 校验配置并启动后台写入线程。
     * @param[in] options 目录、触发门限和队列容量。
     * @throws std::invalid_argument 数值参数或前缀无效。
     */
    explicit AutoRecorder(Options options);
    /// @brief 结束录制并回收后台线程，等价于 close()。
    ~AutoRecorder();
    AutoRecorder(const AutoRecorder&) = delete;
    AutoRecorder& operator=(const AutoRecorder&) = delete;

    /**
     * @brief 注册一个主题，返回后续 submit 使用的通道标识。
     * @param[in] channel 主题、Schema 和预录属性。
     * @return 从 0 开始的通道标识。
     * @throws std::logic_error 已开始提交数据或录制。
     * @throws std::invalid_argument 主题或 Schema 缺失。
     */
    std::uint16_t addChannel(ChannelDefinition channel);
    /**
     * @brief 提交一条已编码的数据包。
     * @param[in] channel 已注册通道标识。
     * @param[in] stamp_ns 消息单调时间，ns，用于触发判断、排序和日志时间。
     * @param[in] payload 已编码的消息字节。
     * @note 未启用、已关闭、通道无效、非预录通道在空闲期或队列满时丢弃。
     */
    void submit(std::uint16_t channel, std::int64_t stamp_ns,
                std::string payload);
    /**
     * @brief 报告车辆水平速度并驱动开始/停止判断。
     * @param[in] stamp_ns 当前消息时间，ns。
     * @param[in] speed_mps 水平速度大小，m/s；非有限值按 0 处理。
     * @param[in] yaw_rate_rps 偏航角速度，rad/s；绝对值超过门限视为运动。
     */
    void reportMotion(std::int64_t stamp_ns, double speed_mps,
                      double yaw_rate_rps = 0);
    /**
     * @brief 标记一个重要事件，触发开始录制或延长事件保持时间。
     * @param[in] stamp_ns 事件时间，ns。
     */
    void markEvent(std::int64_t stamp_ns);
    /// @brief 手动开始录制；空闲时写入一个从指定时间开始的 MCAP 文件。
    void requestStart(std::int64_t stamp_ns, std::string reason);
    /// @brief 手动停止录制并完成当前文件；未录制时忽略。
    void requestStop(std::int64_t stamp_ns, std::string reason);
    /// @brief 等待此前提交的命令全部处理完成。
    void flush();
    /// @brief 停止接收新数据、处理剩余队列并完成当前文件；可重复调用。
    void close();
    /// @brief 当前是否启用输出目录。
    bool enabled() const noexcept;
    /// @brief 当前是否处于录制状态。
    bool recording() const;
    /// @brief 返回当前状态快照。
    Status status() const;
    /// @brief 返回已完成的 MCAP 文件路径。
    std::vector<std::filesystem::path> files() const;
    /// @brief 返回只读配置。
    const Options& options() const noexcept {
      return options_;
    }

  private:
    struct Impl;
    Options options_;
    std::unique_ptr<Impl> impl_;
  };
}  // namespace pure::common::recording
