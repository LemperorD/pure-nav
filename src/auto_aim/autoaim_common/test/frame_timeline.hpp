#pragma once

#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace pure::replay {
  struct FrameTime {
    double elapsed;
    bool accepted;
  };

  // Read the timing columns only. Pose conventions are vehicle-specific.
  inline std::vector<FrameTime> readTimeline(std::istream& in) {
    std::string line;
    if (!std::getline(in, line) || line != "# UnifiedAutoAim frame_info v4") {
      throw std::runtime_error("expected UnifiedAutoAim frame_info v4");
    }
    std::vector<FrameTime> frames;
    double start = 0, previous = 0;
    while (std::getline(in, line)) {
      if (line.empty() || line.front() == '#') {
        continue;
      }
      std::istringstream row(line);
      std::size_t index;
      double dt, time;
      std::string accepted;
      if (!(row >> index >> dt >> time >> accepted) || index != frames.size()
          || !std::isfinite(time) || !std::isfinite(dt) || dt < 0
          || (accepted != "0" && accepted != "1")
          || (!frames.empty()
              && (time <= previous || std::abs(time - previous - dt) > 1e-6))) {
        throw std::runtime_error("invalid frame_info at frame "
                                 + std::to_string(frames.size()));
      }
      if (frames.empty()) {
        start = time;
      }
      frames.push_back({time - start, accepted == "1"});
      previous = time;
    }
    if (in.bad() || frames.empty()) {
      throw std::runtime_error("unreadable or empty frame_info");
    }
    return frames;
  }
}  // namespace pure::replay
