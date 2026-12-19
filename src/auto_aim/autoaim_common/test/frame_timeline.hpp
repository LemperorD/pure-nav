#pragma once

#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "../../../common/replay/timeline.hpp"

namespace pure::replay {
  /// @brief 相机原始采样头和相对回放时间。跨流对齐使用 header。
  struct FrameTime {
    core::DataHeader header;
    double elapsed;
    bool accepted;
  };

  /// @brief 读取 v4 时间列，不推断设备姿态或跨设备时钟偏移。
  inline std::vector<FrameTime> readTimeline(std::istream& in) {
    std::string line;
    if (!std::getline(in, line) || line != "# UnifiedAutoAim frame_info v4") {
      throw std::runtime_error("expected UnifiedAutoAim frame_info v4");
    }
    std::vector<FrameTime> frames;
    std::vector<core::DataHeader> headers;
    double previous = 0;
    while (std::getline(in, line)) {
      if (line.empty() || line.front() == '#') {
        continue;
      }
      std::istringstream row(line);
      std::size_t index;
      double dt, time;
      std::string accepted;
      if (!(row >> index >> dt >> time >> accepted) || index != frames.size()
          || !std::isfinite(time) || time < 0 || time > 9e9
          || !std::isfinite(dt) || dt < 0
          || (accepted != "0" && accepted != "1")
          || (!frames.empty()
              && (time <= previous || std::abs(time - previous - dt) > 1e-6))) {
        throw std::runtime_error("invalid frame_info at frame "
                                 + std::to_string(frames.size()));
      }
      headers.push_back({std::llround(time * 1e9), index, 1,
                         core::Frame::kCamera});
      frames.push_back({headers.back(), 0, accepted == "1"});
      previous = time;
    }
    if (in.bad() || frames.empty()) {
      throw std::runtime_error("unreadable or empty frame_info");
    }
    common::Timeline timeline;
    timeline.add(0, headers);
    for (const auto& event : timeline.events()) {
      frames[event.index].elapsed = event.elapsed_ns * 1e-9;
    }
    return frames;
  }
}  // namespace pure::replay
