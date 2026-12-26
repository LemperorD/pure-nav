#include "goal_command.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>

#include "config/yaml.hpp"

namespace pure::app {
  GoalMailbox::GoalMailbox()
      : GoalMailbox(std::chrono::duration_cast<std::chrono::milliseconds>(
                        std::chrono::system_clock::now().time_since_epoch())
                        .count()) {
  }
  GoalMailbox::GoalMailbox(std::int64_t minimum_issue_ms)
      : minimum_issue_ms_(minimum_issue_ms) {
  }

  std::optional<core::NavigationGoal> GoalMailbox::poll(
      const std::filesystem::path& path, const core::NavigationState& state,
      std::int64_t wall_ms, core::Timestamp now_ns) {
    bool malformed = false;
    try {
      if (!path.empty() && std::filesystem::exists(path)) {
        // Bound the read itself so concurrent replacement cannot bypass the
        // cap.
        std::ifstream file(path, std::ios::binary);
        char buffer[4097];
        file.read(buffer, sizeof(buffer));
        const auto size = file.gcount();
        if (size <= 0 || size > 4096) {
          throw std::invalid_argument("invalid goal size");
        }
        const auto root = YAML::Load(std::string(buffer, size));
        namespace cfg = common::config;
        cfg::keys(root,
                  {"version", "task_id", "session", "frame", "issued_ms",
                   "expires_ms", "action", "x", "y", "z", "yaw"},
                  "web goal");
        cfg::version(root);
        const auto id = cfg::value<std::uint64_t>(root, "task_id");
        if (id == 0) {
          throw std::invalid_argument("invalid task id");
        }
        if (id > last_id_) {
          const auto issued = cfg::value<std::int64_t>(root, "issued_ms");
          const auto expires = cfg::value<std::int64_t>(root, "expires_ms");
          const auto session = cfg::value<std::uint64_t>(root, "session");
          const auto frame = cfg::value<int>(root, "frame");
          const auto action = cfg::value<std::string>(root, "action");
          if (issued < minimum_issue_ms_ || issued < 0
              || issued > wall_ms + 1000 || issued < wall_ms - 30000
              || expires <= wall_ms || expires <= issued
              || expires - issued > 300000 || session != state.header.session
              || frame != static_cast<int>(state.header.frame)
              || (state.header.frame != core::Frame::kMap
                  && state.header.frame != core::Frame::kOdom)
              || (action != "go" && action != "cancel")
              || state.state != core::LocalizationState::kTracking
              || state.header.stamp_ns > now_ns
              || now_ns >= state.valid_until_ns) {
            throw std::invalid_argument("stale or incompatible goal");
          }
          core::NavigationGoal goal;
          goal.header = state.header;
          goal.task_id = id;
          goal.task = action == "go" ? core::NavigationTask::kGoTo
                                     : core::NavigationTask::kHold;
          goal.target.position = {cfg::value<double>(root, "x"),
                                  cfg::value<double>(root, "y"),
                                  cfg::value<double>(root, "z")};
          const double angle = cfg::value<double>(root, "yaw");
          if (!goal.target.position.allFinite()
              || goal.target.position.cwiseAbs().maxCoeff() > 1e5
              || !std::isfinite(angle) || std::abs(angle) > 100) {
            throw std::invalid_argument("invalid goal geometry");
          }
          goal.target.orientation = core::Quaterniond(
              Eigen::AngleAxisd(angle, core::Vec3d::UnitZ()));
          active_ = goal;
          last_id_ = id;
          expires_ms_ = expires;
          status_ = action == "go" ? "accepted" : "cancelled";
        }
      }
    } catch (const std::exception&) {
      malformed = true;
      status_ = "rejected";
    }
    if (!active_) {
      return std::nullopt;
    }
    auto goal = *active_;
    const bool identity_changed = goal.header.session != state.header.session
                               || goal.header.frame != state.header.frame;
    if (malformed || wall_ms >= expires_ms_ || identity_changed) {
      active_->task = core::NavigationTask::kHold;
      goal.task = core::NavigationTask::kHold;
      if (!malformed) {
        status_ = identity_changed ? "session_changed" : "expired";
      }
    }
    goal.header = state.header;
    // Refresh a short lease only while the wall-clock request remains active.
    goal.valid_until_ns = now_ns + 500000000;
    return goal;
  }

  std::optional<core::ChassisMotion> GoalMailbox::pollMotion(
      const std::filesystem::path& path, const core::NavigationState& state,
      std::int64_t wall_ms) {
    try {
      if (path.empty() || !std::filesystem::exists(path)) {
        return std::nullopt;
      }
      std::ifstream file(path, std::ios::binary);
      char buffer[4097];
      file.read(buffer, sizeof(buffer));
      const auto size = file.gcount();
      if (size <= 0 || size > 4096) {
        return std::nullopt;
      }
      const auto root = YAML::Load(std::string(buffer, size));
      namespace cfg = common::config;
      cfg::keys(root,
                {"version", "request_id", "session", "frame", "issued_ms",
                 "expires_ms", "mode", "spin_rate_rps"},
                "web motion");
      cfg::version(root);
      const auto id = cfg::value<std::uint64_t>(root, "request_id");
      if (id == 0 || id <= last_motion_id_) {
        return std::nullopt;
      }
      const auto issued = cfg::value<std::int64_t>(root, "issued_ms");
      const auto expires = cfg::value<std::int64_t>(root, "expires_ms");
      const auto session = cfg::value<std::uint64_t>(root, "session");
      const auto frame = cfg::value<int>(root, "frame");
      const auto mode = cfg::value<std::string>(root, "mode");
      const double rate = cfg::value<double>(root, "spin_rate_rps");
      if (issued < minimum_issue_ms_ || issued < 0 || issued > wall_ms + 1000
          || issued < wall_ms - 30000 || expires <= wall_ms || expires <= issued
          || expires - issued > 300000 || session != state.header.session
          || frame != static_cast<int>(state.header.frame)
          || !std::isfinite(rate) || std::abs(rate) > 30.0) {
        return std::nullopt;
      }
      core::ChassisMotion motion{};
      if (mode == "normal") {
        motion = {core::ChassisMotionMode::kPathNormal, 0.0};
      } else if (mode == "spin" && rate != 0.0) {
        motion = {core::ChassisMotionMode::kSpin, rate};
      } else {
        return std::nullopt;
      }
      last_motion_id_ = id;
      return motion;
    } catch (const std::exception&) {
      return std::nullopt;
    }
  }
}  // namespace pure::app
