#pragma once
#include <algorithm>
#include <map>
#include <stdexcept>
#include <vector>

#include "../../core/data/type_alias.hpp"

namespace pure::common {
  /// @brief 单次联合回放的索引。各流必须先转换到同一单调时钟域，时间单位 ns。
  /// 单线程构建，完成后只读共享。仅保存消息索引，不拷贝图像或点云。
  class Timeline {
  public:
    /// @brief 同时刻按流编号和原始序号分发，调用者分配稳定的流编号。
    struct Event {
      unsigned stream;
      core::DataHeader header;
      std::size_t index;           ///< 在原流中的位置。
      core::Timestamp elapsed_ns;  ///< 相对所有流最早样本的时间。
    };
    /// @brief 追加一条流。重复流、倒序、负时间或跨会话输入均拒绝。
    void add(unsigned stream, const std::vector<core::DataHeader>& headers) {
      if (headers.empty() || streams_.count(stream)) {
        throw std::invalid_argument("empty or duplicate replay stream");
      }
      for (std::size_t i = 0; i < headers.size(); ++i) {
        const auto& h = headers[i];
        if (h.stamp_ns < 0 || h.session != headers.front().session
            || (i
                && (h.stamp_ns < headers[i - 1].stamp_ns
                    || h.sequence <= headers[i - 1].sequence))) {
          throw std::invalid_argument(
              "nonmonotonic replay stream or session change");
        }
      }
      streams_.emplace(stream, headers);
    }
    /// @brief 统一起点，保留晚启动流的偏移和缺帧间隔。
    std::vector<Event> events() const {
      std::vector<Event> result;
      for (const auto& [id, headers] : streams_) {
        for (std::size_t i = 0; i < headers.size(); ++i) {
          result.push_back({id, headers[i], i, 0});
        }
      }
      std::stable_sort(result.begin(), result.end(),
                       [](const Event& a, const Event& b) {
                         return a.header.stamp_ns < b.header.stamp_ns;
                       });
      for (auto& e : result) {
        e.elapsed_ns = e.header.stamp_ns - result.front().header.stamp_ns;
      }
      return result;
    }

  private:
    std::map<unsigned, std::vector<core::DataHeader>> streams_;
  };
}  // namespace pure::common
