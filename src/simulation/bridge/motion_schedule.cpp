#include "motion_schedule.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

namespace pure::simulation {
  namespace {
    std::string trim(const std::string& text) {
      const auto first = text.find_first_not_of(" \t\r\n");
      if (first == std::string::npos) {
        return {};
      }
      const auto last = text.find_last_not_of(" \t\r\n");
      return text.substr(first, last - first + 1);
    }

    double parseStrictDouble(const std::string& token, const char* label) {
      if (token.empty()) {
        throw std::invalid_argument(std::string("empty ") + label);
      }
      std::size_t parsed = 0;
      const double value = std::stod(token, &parsed);
      if (parsed != token.size() || !std::isfinite(value)) {
        throw std::invalid_argument(std::string("invalid ") + label + ": "
                                    + token);
      }
      return value;
    }
  }  // namespace

  MotionSchedule MotionSchedule::parse(const std::string& spec) {
    MotionSchedule schedule;
    const std::string cleaned = trim(spec);
    if (cleaned.empty()) {
      return schedule;
    }
    std::size_t start = 0;
    while (start <= cleaned.size()) {
      const std::size_t comma = cleaned.find(',', start);
      const std::string item = trim(comma == std::string::npos
                                        ? cleaned.substr(start)
                                        : cleaned.substr(start, comma - start));
      if (item.empty()) {
        throw std::invalid_argument("empty entry in spin schedule");
      }
      const std::size_t colon = item.find(':');
      if (colon == std::string::npos
          || item.find(':', colon + 1) != std::string::npos) {
        throw std::invalid_argument("invalid spin schedule entry: " + item);
      }
      const double time_s = parseStrictDouble(trim(item.substr(0, colon)),
                                              "time");
      const double rate_rps = parseStrictDouble(trim(item.substr(colon + 1)),
                                                "spin rate");
      if (time_s < 0.0) {
        throw std::invalid_argument("spin schedule time must be nonnegative");
      }
      if (!schedule.events_.empty()
          && time_s <= schedule.events_.back().time_s) {
        throw std::invalid_argument(
            "spin schedule times must be strictly increasing");
      }
      core::ChassisMotion motion;
      if (rate_rps == 0.0) {
        motion = {core::ChassisMotionMode::kPathNormal, 0.0};
      } else {
        motion = {core::ChassisMotionMode::kSpin, rate_rps};
      }
      schedule.events_.push_back({time_s, motion});
      if (comma == std::string::npos) {
        break;
      }
      start = comma + 1;
    }
    return schedule;
  }

  bool MotionSchedule::advance(double sim_time_s,
                               core::ChassisMotion& current) noexcept {
    bool applied = false;
    while (cursor_ < events_.size()
           && events_[cursor_].time_s <= sim_time_s + 1e-9) {
      current = events_[cursor_].motion;
      ++cursor_;
      applied = true;
    }
    return applied;
  }
}  // namespace pure::simulation
