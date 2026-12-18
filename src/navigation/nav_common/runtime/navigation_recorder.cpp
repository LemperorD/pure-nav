#include "nav_common/runtime/navigation_recorder.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <utility>

#include "nav_common/runtime/navigation_runtime.hpp"

namespace pure::app {
  namespace {
    constexpr std::size_t kMaxPointCloudPoints = 20000;

    constexpr const char* kStateSchema = R"json({
      "title": "pure_nav.NavigationState",
      "type": "object",
      "properties": {
        "stamp_ns": {"type": "string"},
        "sequence": {"type": "string"},
        "session": {"type": "string"},
        "frame": {"type": "string"},
        "tracked_frame": {"type": "string"},
        "scan_sequence": {"type": "string"},
        "scan_session": {"type": "string"},
        "localization_state": {"type": "integer"},
        "valid_until_ns": {"type": "string"},
        "x": {"type": "number"}, "y": {"type": "number"},
        "z": {"type": "number"},
        "qx": {"type": "number"}, "qy": {"type": "number"},
        "qz": {"type": "number"}, "qw": {"type": "number"},
        "vx": {"type": "number"}, "vy": {"type": "number"},
        "vz": {"type": "number"},
        "wx": {"type": "number"}, "wy": {"type": "number"},
        "wz": {"type": "number"},
        "speed_mps": {"type": "number"}
      }
    })json";
    constexpr const char* kCommandSchema = R"json({
      "title": "pure_nav.ChassisCommand",
      "type": "object",
      "properties": {
        "stamp_ns": {"type": "string"},
        "sequence": {"type": "string"},
        "session": {"type": "string"},
        "frame": {"type": "string"},
        "valid_until_ns": {"type": "string"},
        "status": {"type": "integer"},
        "vx": {"type": "number"}, "vy": {"type": "number"},
        "vz": {"type": "number"},
        "yaw_rate_rps": {"type": "number"}
      }
    })json";
    constexpr const char* kEventSchema = R"json({
      "title": "pure_nav.NavigationEvent",
      "type": "object",
      "properties": {
        "stamp_ns": {"type": "string"},
        "type": {"type": "string"},
        "detail": {"type": "string"}
      }
    })json";
    constexpr const char* kGoalSchema = R"json({
      "title": "pure_nav.NavigationGoal",
      "type": "object",
      "properties": {
        "stamp_ns": {"type": "string"},
        "session": {"type": "string"},
        "task_id": {"type": "string"},
        "task": {"type": "string"},
        "frame": {"type": "string"},
        "target_x": {"type": "number"}, "target_y": {"type": "number"},
        "target_z": {"type": "number"},
        "target_qx": {"type": "number"}, "target_qy": {"type": "number"},
        "target_qz": {"type": "number"}, "target_qw": {"type": "number"},
        "position_tolerance_m": {"type": "number"},
        "heading_tolerance_rad": {"type": "number"},
        "valid_until_ns": {"type": "string"},
        "passage_id": {"type": "string"}
      }
    })json";
    constexpr const char* kTrajectorySchema = R"json({
      "title": "pure_nav.Trajectory",
      "type": "object",
      "properties": {
        "stamp_ns": {"type": "string"},
        "sequence": {"type": "string"},
        "session": {"type": "string"},
        "frame": {"type": "string"},
        "task_id": {"type": "string"},
        "terrain_sequence": {"type": "string"},
        "terrain_session": {"type": "string"},
        "status": {"type": "integer"},
        "recovering": {"type": "boolean"},
        "translation": {"type": "string"},
        "valid_until_ns": {"type": "string"},
        "goal_position": {"type": "array", "items": {"type": "number"}},
        "waypoints": {
          "type": "array",
          "items": {
            "type": "object",
            "properties": {
              "x": {"type": "number"}, "y": {"type": "number"},
              "z": {"type": "number"},
              "qx": {"type": "number"}, "qy": {"type": "number"},
              "qz": {"type": "number"}, "qw": {"type": "number"},
              "vx": {"type": "number"}, "vy": {"type": "number"},
              "vz": {"type": "number"},
              "yaw_rate_rps": {"type": "number"},
              "t": {"type": "number"},
              "terrain": {"type": "integer"}
            }
          }
        }
      }
    })json";
    constexpr const char* kTerrainSchema = R"json({
      "title": "pure_nav.TerrainSummary",
      "type": "object",
      "properties": {
        "stamp_ns": {"type": "string"},
        "status": {"type": "integer"},
        "surface_width": {"type": "integer"},
        "surface_height": {"type": "integer"},
        "resolution_m": {"type": "number"},
        "origin_x": {"type": "number"}, "origin_y": {"type": "number"},
        "surface_valid_until_ns": {"type": "string"},
        "dynamic_obstacle_count": {"type": "integer"},
        "passage_count": {"type": "integer"},
        "volume_width": {"type": "integer"},
        "volume_height": {"type": "integer"},
        "volume_depth": {"type": "integer"}
      }
    })json";
    constexpr const char* kObstaclesSchema = R"json({
      "title": "pure_nav.DynamicObstacles",
      "type": "object",
      "properties": {
        "stamp_ns": {"type": "string"},
        "frame": {"type": "string"},
        "obstacles": {
          "type": "array",
          "items": {
            "type": "object",
            "properties": {
              "id": {"type": "string"},
              "x": {"type": "number"}, "y": {"type": "number"},
              "z": {"type": "number"},
              "vx": {"type": "number"}, "vy": {"type": "number"},
              "vz": {"type": "number"},
              "radius_m": {"type": "number"},
              "valid_until_ns": {"type": "string"},
              "confirmed": {"type": "boolean"}
            }
          }
        }
      }
    })json";
    constexpr const char* kImuSchema = R"json({
      "title": "pure_nav.ImuSample",
      "type": "object",
      "properties": {
        "stamp_ns": {"type": "string"},
        "ax": {"type": "number"}, "ay": {"type": "number"},
        "az": {"type": "number"},
        "gx": {"type": "number"}, "gy": {"type": "number"},
        "gz": {"type": "number"}
      }
    })json";
    constexpr const char* kFrameTransformSchema = R"json({
      "title": "foxglove.FrameTransform",
      "type": "object",
      "properties": {
        "timestamp": {
          "type": "object",
          "properties": {
            "sec": {"type": "integer"},
            "nsec": {"type": "integer"}
          },
          "required": ["sec", "nsec"]
        },
        "parent_frame_id": {"type": "string"},
        "child_frame_id": {"type": "string"},
        "translation": {
          "type": "object",
          "properties": {
            "x": {"type": "number"},
            "y": {"type": "number"},
            "z": {"type": "number"}
          },
          "required": ["x", "y", "z"]
        },
        "rotation": {
          "type": "object",
          "properties": {
            "x": {"type": "number"},
            "y": {"type": "number"},
            "z": {"type": "number"},
            "w": {"type": "number"}
          },
          "required": ["x", "y", "z", "w"]
        }
      },
      "required": ["timestamp", "parent_frame_id", "child_frame_id",
                   "translation", "rotation"]
    })json";
    constexpr const char* kPointCloudSchema = R"json({
      "title": "foxglove.PointCloud",
      "type": "object",
      "properties": {
        "timestamp": {
          "type": "object",
          "properties": {
            "sec": {"type": "integer"},
            "nsec": {"type": "integer"}
          },
          "required": ["sec", "nsec"]
        },
        "frame_id": {"type": "string"},
        "pose": {
          "type": "object",
          "properties": {
            "position": {
              "type": "object",
              "properties": {
                "x": {"type": "number"},
                "y": {"type": "number"},
                "z": {"type": "number"}
              },
              "required": ["x", "y", "z"]
            },
            "orientation": {
              "type": "object",
              "properties": {
                "x": {"type": "number"},
                "y": {"type": "number"},
                "z": {"type": "number"},
                "w": {"type": "number"}
              },
              "required": ["x", "y", "z", "w"]
            }
          },
          "required": ["position", "orientation"]
        },
        "point_stride": {"type": "integer"},
        "fields": {
          "type": "array",
          "items": {
            "type": "object",
            "properties": {
              "name": {"type": "string"},
              "offset": {"type": "integer"},
              "type": {"type": "integer"}
            },
            "required": ["name", "offset", "type"]
          }
        },
        "data": {"type": "string", "contentEncoding": "base64"}
      },
      "required": ["timestamp", "frame_id", "pose", "point_stride", "fields",
                   "data"]
    })json";

    std::string escapeJson(std::string_view value) {
      std::string out;
      out.reserve(value.size() + 8);
      for (const char c : value) {
        switch (c) {
          case '\\':
            out += "\\\\";
            break;
          case '"':
            out += "\\\"";
            break;
          case '\n':
            out += "\\n";
            break;
          case '\r':
            out += "\\r";
            break;
          case '\t':
            out += "\\t";
            break;
          default:
            if (static_cast<unsigned char>(c) < 0x20) {
              char buffer[8];
              std::snprintf(buffer, sizeof(buffer), "\\u%04x",
                            static_cast<unsigned char>(c));
              out += buffer;
            } else {
              out.push_back(c);
            }
            break;
        }
      }
      return out;
    }

    std::string number(double value) {
      if (!std::isfinite(value)) {
        return "null";
      }
      std::ostringstream out;
      out.imbue(std::locale::classic());
      out << std::setprecision(10) << value;
      return out.str();
    }

    std::string frameName(core::Frame frame) {
      switch (frame) {
        case core::Frame::kMap:
          return "map";
        case core::Frame::kOdom:
          return "odom";
        case core::Frame::kBase:
          return "base";
        case core::Frame::kLidar:
          return "lidar";
        case core::Frame::kCamera:
          return "camera";
        case core::Frame::kGimbal:
          return "gimbal";
        case core::Frame::kImu:
          return "imu";
        case core::Frame::kUnknown:
          return "unknown";
      }
      return "unknown";
    }

    std::string translationName(core::TranslationMode mode) {
      return mode == core::TranslationMode::kTimedVelocity ? "timed_velocity"
                                                           : "track_trajectory";
    }

    std::string taskName(core::NavigationTask task) {
      switch (task) {
        case core::NavigationTask::kHold:
          return "hold";
        case core::NavigationTask::kGoTo:
          return "go_to";
        case core::NavigationTask::kPatrol:
          return "patrol";
        case core::NavigationTask::kReturnToSupply:
          return "return_to_supply";
        case core::NavigationTask::kTraversePassage:
          return "traverse_passage";
      }
      return "unknown";
    }

    std::string base64(const std::string& input) {
      static constexpr char kAlphabet[] =
          "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
      std::string out;
      out.reserve((input.size() + 2) / 3 * 4);
      const auto* data = reinterpret_cast<const unsigned char*>(input.data());
      for (std::size_t i = 0; i < input.size(); i += 3) {
        const auto a = data[i];
        const auto b = i + 1 < input.size() ? data[i + 1] : 0;
        const auto c = i + 2 < input.size() ? data[i + 2] : 0;
        out.push_back(kAlphabet[a >> 2]);
        out.push_back(kAlphabet[((a & 0x03) << 4) | (b >> 4)]);
        out.push_back(i + 1 < input.size()
                          ? kAlphabet[((b & 0x0F) << 2) | (c >> 6)]
                          : '=');
        out.push_back(i + 2 < input.size() ? kAlphabet[c & 0x3F] : '=');
      }
      return out;
    }

    void appendTimestamp(std::ostream& out, std::int64_t wall_ns) {
      const auto value = wall_ns > 0 ? static_cast<std::uint64_t>(wall_ns) : 0;
      out << "{\"sec\":" << value / 1000000000ULL
          << ",\"nsec\":" << value % 1000000000ULL << '}';
    }

    void appendPose(std::ostream& out, const core::Pose3D& pose) {
      const auto& p = pose.position;
      const auto& q = pose.orientation;
      out << "{\"x\":" << number(p.x()) << ",\"y\":" << number(p.y())
          << ",\"z\":" << number(p.z()) << ",\"qx\":" << number(q.x())
          << ",\"qy\":" << number(q.y()) << ",\"qz\":" << number(q.z())
          << ",\"qw\":" << number(q.w()) << '}';
    }

    std::int64_t headerStamp(const core::DataHeader& header) {
      return header.stamp_ns > 0 ? header.stamp_ns : 0;
    }
  }  // namespace

  NavigationRecorder::NavigationRecorder(common::recording::Options options)
      : options_(std::move(options)), auto_recorder_(options_) {
    const auto now_system = std::chrono::system_clock::now();
    const auto now_steady = std::chrono::steady_clock::now();
    wall_offset_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
                          now_system.time_since_epoch())
                          .count()
                    - std::chrono::duration_cast<std::chrono::nanoseconds>(
                          now_steady.time_since_epoch())
                          .count();
    last_emit_ns_.fill(std::numeric_limits<std::int64_t>::min());

    auto add = [this](const char* topic, const char* schema_name,
                      const char* schema, bool pre_roll) {
      common::recording::ChannelDefinition channel;
      channel.topic = topic;
      channel.schema_name = schema_name;
      channel.schema_data = schema;
      channel.pre_roll = pre_roll;
      return auto_recorder_.addChannel(std::move(channel));
    };
    state_channel_ = add("/pn/state", "pure_nav.NavigationState", kStateSchema,
                         true);
    command_channel_ = add("/pn/command", "pure_nav.ChassisCommand",
                           kCommandSchema, true);
    event_channel_ = add("/pn/event", "pure_nav.NavigationEvent", kEventSchema,
                         true);
    goal_channel_ = add("/pn/goal", "pure_nav.NavigationGoal", kGoalSchema,
                        true);
    global_route_channel_ = add("/pn/global_route", "pure_nav.Trajectory",
                                kTrajectorySchema, true);
    local_trajectory_channel_ = add(
        "/pn/local_trajectory", "pure_nav.Trajectory", kTrajectorySchema, true);
    terrain_channel_ = add("/pn/terrain", "pure_nav.TerrainSummary",
                           kTerrainSchema, true);
    obstacles_channel_ = add("/pn/dynamic_obstacles",
                             "pure_nav.DynamicObstacles", kObstaclesSchema,
                             true);
    pose_channel_ = add("/pn/pose", "foxglove.FrameTransform",
                        kFrameTransformSchema, true);
    imu_channel_ = add("/pn/imu", "pure_nav.ImuSample", kImuSchema, false);
    global_points_channel_ = add("/pn/global_route_points",
                                 "foxglove.PointCloud", kPointCloudSchema,
                                 false);
    local_points_channel_ = add("/pn/local_trajectory_points",
                                "foxglove.PointCloud", kPointCloudSchema,
                                false);
    scan_channel_ = add("/pn/scan", "foxglove.PointCloud", kPointCloudSchema,
                        false);
    map_channel_ = add("/pn/map", "foxglove.PointCloud", kPointCloudSchema,
                       false);
    surface_channel_ = add("/pn/surface", "foxglove.PointCloud",
                           kPointCloudSchema, false);
    esdf_channel_ = add("/pn/esdf", "foxglove.PointCloud", kPointCloudSchema,
                        false);
  }

  NavigationRecorder::~NavigationRecorder() {
    auto_recorder_.close();
  }

  bool NavigationRecorder::enabled() const {
    return auto_recorder_.enabled();
  }

  bool NavigationRecorder::recording() const {
    return auto_recorder_.recording();
  }

  common::recording::Status NavigationRecorder::status() const {
    return auto_recorder_.status();
  }

  std::vector<std::filesystem::path> NavigationRecorder::files() const {
    return auto_recorder_.files();
  }

  void NavigationRecorder::close() {
    auto_recorder_.close();
  }

  void NavigationRecorder::flush() {
    auto_recorder_.flush();
  }

  std::int64_t NavigationRecorder::wallFromStamp(std::int64_t stamp_ns) const {
    return stamp_ns > 0 ? stamp_ns + wall_offset_ns_ : wall_offset_ns_;
  }

  std::int64_t NavigationRecorder::eventStamp(std::int64_t stamp_ns) const {
    if (stamp_ns > 0) {
      return stamp_ns;
    }
    std::int64_t last = 0;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      last = last_state_stamp_;
    }
    if (last > 0) {
      return last;
    }
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
  }

  bool NavigationRecorder::allow(Topic topic, std::int64_t stamp_ns,
                                 std::int64_t interval_ns) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    auto& last = last_emit_ns_[static_cast<std::size_t>(topic)];
    if (last != std::numeric_limits<std::int64_t>::min()
        && stamp_ns - last < interval_ns) {
      return false;
    }
    last = stamp_ns;
    return true;
  }

  void NavigationRecorder::submit(std::uint16_t channel, std::int64_t stamp_ns,
                                  std::string payload) {
    auto_recorder_.submit(channel, stamp_ns, std::move(payload));
  }

  void NavigationRecorder::recordState(const core::NavigationState& state) {
    auto stamp = headerStamp(state.header);
    if (stamp == 0) {
      stamp = eventStamp(0);
    }
    std::string transition_type;
    std::string transition_detail;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      last_state_stamp_ = stamp;
      if (has_previous_localization_
          && state.header.session != previous_session_
          && previous_session_ != 0) {
        transition_type = "session_changed";
        transition_detail = "navigation session changed";
      } else if (state.state != previous_localization_
                 && state.state != core::LocalizationState::kTracking
                 && state.state != core::LocalizationState::kInitializing) {
        transition_type = "localization_state";
        transition_detail = state.state == core::LocalizationState::kLost
                              ? "lost"
                              : "degraded";
      }
      previous_localization_ = state.state;
      previous_session_ = state.header.session;
      has_previous_localization_ = true;
    }
    if (!transition_type.empty()) {
      recordEvent(stamp, transition_type, transition_detail, true);
    }
    if (allow(Topic::kState, stamp, 50000000LL)) {
      submitState(state);
    }
    if (allow(Topic::kPose, stamp, 50000000LL)) {
      submitPose(state);
    }
    if (state.linear_velocity.allFinite()) {
      auto_recorder_.reportMotion(stamp,
                                  state.linear_velocity.head<2>().norm());
    } else {
      auto_recorder_.reportMotion(stamp, 0);
    }
  }

  void NavigationRecorder::submitState(const core::NavigationState& state) {
    const auto& p = state.pose.position;
    const auto& q = state.pose.orientation;
    const auto& v = state.linear_velocity;
    const auto& w = state.angular_velocity;
    const auto speed = v.allFinite() ? v.head<2>().norm() : 0;
    const auto parent = frameName(state.header.frame) == "unknown"
                          ? "map"
                          : frameName(state.header.frame);
    const auto tracked = frameName(state.tracked_frame) == "unknown"
                           ? "base"
                           : frameName(state.tracked_frame);
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << "{\"stamp_ns\":\"" << state.header.stamp_ns << "\",\"sequence\":\""
        << state.header.sequence << "\",\"session\":\"" << state.header.session
        << "\",\"frame\":\"" << parent << "\",\"tracked_frame\":\"" << tracked
        << "\",\"scan_sequence\":\"" << state.scan_sequence
        << "\",\"scan_session\":\"" << state.scan_session
        << "\",\"localization_state\":" << static_cast<int>(state.state)
        << ",\"valid_until_ns\":\"" << state.valid_until_ns
        << "\",\"x\":" << number(p.x()) << ",\"y\":" << number(p.y())
        << ",\"z\":" << number(p.z()) << ",\"qx\":" << number(q.x())
        << ",\"qy\":" << number(q.y()) << ",\"qz\":" << number(q.z())
        << ",\"qw\":" << number(q.w()) << ",\"vx\":" << number(v.x())
        << ",\"vy\":" << number(v.y()) << ",\"vz\":" << number(v.z())
        << ",\"wx\":" << number(w.x()) << ",\"wy\":" << number(w.y())
        << ",\"wz\":" << number(w.z()) << ",\"speed_mps\":" << number(speed)
        << '}';
    submit(state_channel_, headerStamp(state.header), out.str());
  }

  void NavigationRecorder::submitPose(const core::NavigationState& state) {
    const auto parent = frameName(state.header.frame) == "unknown"
                          ? "map"
                          : frameName(state.header.frame);
    const auto child = frameName(state.tracked_frame) == "unknown"
                         ? "base"
                         : frameName(state.tracked_frame);
    const auto& p = state.pose.position;
    const auto& q = state.pose.orientation;
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << "{\"timestamp\":";
    appendTimestamp(out, wallFromStamp(headerStamp(state.header)));
    out << ",\"parent_frame_id\":\"" << parent << "\",\"child_frame_id\":\""
        << child << "\",\"translation\":{\"x\":" << number(p.x())
        << ",\"y\":" << number(p.y()) << ",\"z\":" << number(p.z())
        << "},\"rotation\":{\"x\":" << number(q.x())
        << ",\"y\":" << number(q.y()) << ",\"z\":" << number(q.z())
        << ",\"w\":" << number(q.w()) << "}}";
    submit(pose_channel_, headerStamp(state.header), out.str());
  }

  void NavigationRecorder::recordCommand(const core::ChassisCommand& command) {
    auto stamp = headerStamp(command.header);
    if (stamp == 0) {
      stamp = eventStamp(0);
    }
    if (!allow(Topic::kCommand, stamp, 0)) {
      return;
    }
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << "{\"stamp_ns\":\"" << command.header.stamp_ns << "\",\"sequence\":\""
        << command.header.sequence << "\",\"session\":\""
        << command.header.session << "\",\"frame\":\""
        << frameName(command.header.frame) << "\",\"valid_until_ns\":\""
        << command.valid_until_ns
        << "\",\"status\":" << static_cast<int>(command.status)
        << ",\"vx\":" << number(command.linear_velocity.x())
        << ",\"vy\":" << number(command.linear_velocity.y())
        << ",\"vz\":" << number(command.linear_velocity.z())
        << ",\"yaw_rate_rps\":" << number(command.yaw_rate_rps) << '}';
    submit(command_channel_, stamp, out.str());
  }

  void NavigationRecorder::recordInput(const core::LocalizationInput& input) {
    recordScan(input.scan);
    if (auto_recorder_.recording()) {
      recordImu(input.imu);
    }
  }

  void NavigationRecorder::recordGoal(const core::NavigationGoal& goal) {
    auto stamp = headerStamp(goal.header);
    if (stamp == 0) {
      stamp = eventStamp(0);
    }
    if (!allow(Topic::kGoal, stamp, 1000000000LL)) {
      return;
    }
    const auto& p = goal.target.position;
    const auto& q = goal.target.orientation;
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << "{\"stamp_ns\":\"" << goal.header.stamp_ns << "\",\"session\":\""
        << goal.header.session << "\",\"task_id\":\"" << goal.task_id
        << "\",\"task\":\"" << taskName(goal.task) << "\",\"frame\":\""
        << frameName(goal.header.frame) << "\",\"target_x\":" << number(p.x())
        << ",\"target_y\":" << number(p.y())
        << ",\"target_z\":" << number(p.z())
        << ",\"target_qx\":" << number(q.x())
        << ",\"target_qy\":" << number(q.y())
        << ",\"target_qz\":" << number(q.z())
        << ",\"target_qw\":" << number(q.w())
        << ",\"position_tolerance_m\":" << number(goal.position_tolerance_m)
        << ",\"heading_tolerance_rad\":" << number(goal.heading_tolerance_rad)
        << ",\"valid_until_ns\":\"" << goal.valid_until_ns
        << "\",\"passage_id\":\"" << goal.passage_id << "\"}";
    submit(goal_channel_, stamp, out.str());
  }

  void NavigationRecorder::recordTrajectory(const core::Trajectory& trajectory,
                                            bool global) {
    auto stamp = headerStamp(trajectory.header);
    if (stamp == 0) {
      stamp = eventStamp(0);
    }
    const auto summary_topic = global ? Topic::kGlobalRoute
                                      : Topic::kLocalTrajectory;
    const auto points_topic = global ? Topic::kGlobalPoints
                                     : Topic::kLocalPoints;
    if (allow(summary_topic, stamp, 200000000LL)) {
      std::ostringstream out;
      out.imbue(std::locale::classic());
      out << "{\"stamp_ns\":\"" << trajectory.header.stamp_ns
          << "\",\"sequence\":\"" << trajectory.header.sequence
          << "\",\"session\":\"" << trajectory.header.session
          << "\",\"frame\":\"" << frameName(trajectory.header.frame)
          << "\",\"task_id\":\"" << trajectory.task_id
          << "\",\"terrain_sequence\":\"" << trajectory.terrain_sequence
          << "\",\"terrain_session\":\"" << trajectory.terrain_session
          << "\",\"status\":" << static_cast<int>(trajectory.status)
          << ",\"recovering\":" << (trajectory.recovering ? "true" : "false")
          << ",\"translation\":\"" << translationName(trajectory.translation)
          << "\",\"valid_until_ns\":\"" << trajectory.valid_until_ns
          << "\",\"goal_position\":";
      if (trajectory.goal_position) {
        out << '[' << number(trajectory.goal_position->x()) << ','
            << number(trajectory.goal_position->y()) << ','
            << number(trajectory.goal_position->z()) << ']';
      } else {
        out << "null";
      }
      out << ",\"waypoints\":[";
      bool first = true;
      for (const auto& waypoint : trajectory.waypoints) {
        if (!first) {
          out << ',';
        }
        first = false;
        out << "{";
        appendPose(out, waypoint.pose);
        out << ",\"vx\":" << number(waypoint.linear_velocity.x())
            << ",\"vy\":" << number(waypoint.linear_velocity.y())
            << ",\"vz\":" << number(waypoint.linear_velocity.z())
            << ",\"yaw_rate_rps\":" << number(waypoint.yaw_rate_rps)
            << ",\"t\":" << number(waypoint.time_from_start_s)
            << ",\"terrain\":" << static_cast<int>(waypoint.terrain) << '}';
      }
      out << "]}";
      submit(global ? global_route_channel_ : local_trajectory_channel_, stamp,
             out.str());
    }
    if (!auto_recorder_.recording() || !allow(points_topic, stamp, 200000000LL)
        || trajectory.waypoints.empty()) {
      return;
    }
    std::vector<core::LidarPoint> points;
    points.reserve(trajectory.waypoints.size());
    for (const auto& waypoint : trajectory.waypoints) {
      core::LidarPoint point;
      point.position = waypoint.pose.position.cast<float>();
      point.intensity = static_cast<float>(waypoint.time_from_start_s);
      points.push_back(point);
    }
    const auto frame = frameName(trajectory.header.frame);
    std::ostringstream out;
    out.imbue(std::locale::classic());
    const auto size = std::min(points.size(), kMaxPointCloudPoints);
    const auto stride = points.size() <= kMaxPointCloudPoints
                          ? 1
                          : (points.size() + kMaxPointCloudPoints - 1)
                                / kMaxPointCloudPoints;
    std::string raw;
    raw.resize(size * 16);
    std::size_t packed = 0;
    for (std::size_t i = 0; i < points.size() && packed < size; i += stride) {
      const auto& point = points[i];
      if (!point.position.allFinite()) {
        continue;
      }
      const auto offset = packed * 16;
      std::memcpy(&raw[offset], point.position.data(), 12);
      std::memcpy(&raw[offset + 12], &point.intensity, 4);
      ++packed;
    }
    raw.resize(packed * 16);
    out << "{\"timestamp\":";
    appendTimestamp(out, wallFromStamp(stamp));
    out << ",\"frame_id\":\"" << frame
        << "\",\"pose\":{\"position\":{\"x\":0,\"y\":0,\"z\":0},"
           "\"orientation\":{\"x\":0,\"y\":0,\"z\":0,\"w\":1}},"
           "\"point_stride\":16,\"fields\":["
           "{\"name\":\"x\",\"offset\":0,\"type\":7},"
           "{\"name\":\"y\",\"offset\":4,\"type\":7},"
           "{\"name\":\"z\",\"offset\":8,\"type\":7},"
           "{\"name\":\"intensity\",\"offset\":12,\"type\":7}],"
           "\"data\":\""
        << base64(raw) << "\"}";
    submit(global ? global_points_channel_ : local_points_channel_, stamp,
           out.str());
  }

  void NavigationRecorder::recordTerrain(const core::TerrainMap& terrain,
                                         const core::NavigationState& state) {
    const auto& surface = terrain.surface;
    auto stamp = surface.header.stamp_ns;
    if (stamp == 0) {
      stamp = headerStamp(state.header);
    }
    if (stamp == 0) {
      stamp = eventStamp(0);
    }
    if (allow(Topic::kTerrain, stamp, 500000000LL)) {
      const auto& volume = terrain.volume;
      std::ostringstream out;
      out.imbue(std::locale::classic());
      out << "{\"stamp_ns\":\"" << surface.header.stamp_ns
          << "\",\"status\":" << static_cast<int>(terrain.status)
          << ",\"surface_width\":" << surface.width
          << ",\"surface_height\":" << surface.height
          << ",\"resolution_m\":" << number(surface.resolution_m)
          << ",\"origin_x\":" << number(surface.origin.x)
          << ",\"origin_y\":" << number(surface.origin.y)
          << ",\"surface_valid_until_ns\":\"" << surface.valid_until_ns
          << "\",\"dynamic_obstacle_count\":"
          << terrain.dynamic_obstacles.size()
          << ",\"passage_count\":" << terrain.passages.size()
          << ",\"volume_width\":" << (volume ? volume->width : 0)
          << ",\"volume_height\":" << (volume ? volume->height : 0)
          << ",\"volume_depth\":" << (volume ? volume->depth : 0) << '}';
      submit(terrain_channel_, stamp, out.str());
    }
    recordObstacles(terrain.dynamic_obstacles, surface.header);
    if (surface.width > 0 && surface.height > 0 && surface.resolution_m > 0) {
      recordSurface(surface, stamp);
    }
  }

  void NavigationRecorder::recordObstacles(
      const std::vector<core::DynamicObstacle>& obstacles,
      const core::DataHeader& header) {
    auto stamp = headerStamp(header);
    if (stamp == 0) {
      if (obstacles.empty()) {
        return;
      }
      stamp = headerStamp(obstacles.front().header);
    }
    if (stamp == 0) {
      stamp = eventStamp(0);
    }
    if (!allow(Topic::kObstacles, stamp, 200000000LL)) {
      return;
    }
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << "{\"stamp_ns\":\"" << stamp << "\",\"frame\":\""
        << frameName(header.frame) << "\",\"obstacles\":[";
    bool first = true;
    for (const auto& obstacle : obstacles) {
      if (!first) {
        out << ',';
      }
      first = false;
      out << "{\"id\":\"" << obstacle.track_id
          << "\",\"x\":" << number(obstacle.position.x())
          << ",\"y\":" << number(obstacle.position.y())
          << ",\"z\":" << number(obstacle.position.z())
          << ",\"vx\":" << number(obstacle.velocity.x())
          << ",\"vy\":" << number(obstacle.velocity.y())
          << ",\"vz\":" << number(obstacle.velocity.z())
          << ",\"radius_m\":" << number(obstacle.radius_m)
          << ",\"valid_until_ns\":\"" << obstacle.valid_until_ns
          << "\",\"confirmed\":" << (obstacle.confirmed ? "true" : "false")
          << '}';
    }
    out << "]}";
    submit(obstacles_channel_, stamp, out.str());
  }

  void NavigationRecorder::recordSurface(const core::GridMap2D& surface,
                                         std::int64_t stamp_ns) {
    if (!auto_recorder_.recording() || !surface.valid()
        || !allow(Topic::kSurface, stamp_ns, 1000000000LL)) {
      return;
    }
    std::vector<core::LidarPoint> points;
    const auto stride = std::max<std::size_t>(
        1, surface.cells.size() / kMaxPointCloudPoints
               + (surface.cells.size() % kMaxPointCloudPoints != 0));
    points.reserve(surface.cells.size() / stride + 1);
    for (std::size_t i = 0; i < surface.cells.size(); i += stride) {
      const auto& cell = surface.cells[i];
      if (!std::isfinite(cell.ground_z)) {
        continue;
      }
      const auto x = i % surface.width;
      const auto y = i / surface.width;
      core::LidarPoint point;
      point.position.x() = static_cast<float>(
          surface.origin.x + (x + .5) * surface.resolution_m);
      point.position.y() = static_cast<float>(
          surface.origin.y + (y + .5) * surface.resolution_m);
      point.position.z() = static_cast<float>(cell.ground_z);
      point.intensity = static_cast<float>(cell.type);
      points.push_back(point);
    }
    if (points.empty()) {
      return;
    }
    const auto frame = frameName(surface.header.frame);
    std::ostringstream out;
    out.imbue(std::locale::classic());
    const auto size = std::min(points.size(), kMaxPointCloudPoints);
    std::string raw;
    raw.resize(size * 16);
    for (std::size_t i = 0; i < size; ++i) {
      const auto offset = i * 16;
      std::memcpy(&raw[offset], points[i].position.data(), 12);
      std::memcpy(&raw[offset + 12], &points[i].intensity, 4);
    }
    out << "{\"timestamp\":";
    appendTimestamp(out, wallFromStamp(stamp_ns));
    out << ",\"frame_id\":\"" << frame
        << "\",\"pose\":{\"position\":{\"x\":0,\"y\":0,\"z\":0},"
           "\"orientation\":{\"x\":0,\"y\":0,\"z\":0,\"w\":1}},"
           "\"point_stride\":16,\"fields\":["
           "{\"name\":\"x\",\"offset\":0,\"type\":7},"
           "{\"name\":\"y\",\"offset\":4,\"type\":7},"
           "{\"name\":\"z\",\"offset\":8,\"type\":7},"
           "{\"name\":\"intensity\",\"offset\":12,\"type\":7}],"
           "\"data\":\""
        << base64(raw) << "\"}";
    submit(surface_channel_, stamp_ns, out.str());
  }

  void NavigationRecorder::recordPointTopic(Topic topic, std::uint16_t channel,
                                            const core::PointCloudMap& cloud,
                                            const std::string& frame,
                                            std::int64_t stamp_ns,
                                            std::size_t max_points) {
    if (!auto_recorder_.recording() || cloud.points.empty()
        || !allow(topic, stamp_ns, 200000000LL)) {
      return;
    }
    const auto stride = max_points == 0 || cloud.points.size() <= max_points
                          ? 1
                          : (cloud.points.size() + max_points - 1) / max_points;
    const auto count = std::min<std::size_t>(
        max_points == 0 ? cloud.points.size() : max_points,
        (cloud.points.size() + stride - 1) / stride);
    std::string raw;
    raw.resize(count * 16);
    std::size_t packed = 0;
    for (std::size_t i = 0; i < cloud.points.size() && packed < count;
         i += stride) {
      const auto& point = cloud.points[i];
      if (!point.position.allFinite()) {
        continue;
      }
      const auto offset = packed * 16;
      std::memcpy(&raw[offset], point.position.data(), 12);
      std::memcpy(&raw[offset + 12], &point.intensity, 4);
      ++packed;
    }
    raw.resize(packed * 16);
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << "{\"timestamp\":";
    appendTimestamp(out, wallFromStamp(stamp_ns));
    out << ",\"frame_id\":\"" << (frame.empty() ? "unknown" : frame)
        << "\",\"pose\":{\"position\":{\"x\":0,\"y\":0,\"z\":0},"
           "\"orientation\":{\"x\":0,\"y\":0,\"z\":0,\"w\":1}},"
           "\"point_stride\":16,\"fields\":["
           "{\"name\":\"x\",\"offset\":0,\"type\":7},"
           "{\"name\":\"y\",\"offset\":4,\"type\":7},"
           "{\"name\":\"z\",\"offset\":8,\"type\":7},"
           "{\"name\":\"intensity\",\"offset\":12,\"type\":7}],"
           "\"data\":\""
        << base64(raw) << "\"}";
    submit(channel, stamp_ns, out.str());
  }

  void NavigationRecorder::recordScan(const core::PointCloudMap& scan) {
    auto stamp = headerStamp(scan.header);
    if (stamp == 0) {
      stamp = eventStamp(0);
    }
    recordPointTopic(Topic::kScan, scan_channel_, scan,
                     frameName(scan.header.frame), stamp, kMaxPointCloudPoints);
  }

  void NavigationRecorder::recordMap(const core::PointCloudMap& map) {
    auto stamp = headerStamp(map.header);
    if (stamp == 0) {
      stamp = eventStamp(0);
    }
    recordPointTopic(Topic::kMap, map_channel_, map,
                     frameName(map.header.frame), stamp, kMaxPointCloudPoints);
  }

  void NavigationRecorder::recordSnapshot(
      const NavigationDebugSnapshot& snapshot) {
    recordState(snapshot.state);
    recordGoal(snapshot.goal);
    recordTrajectory(snapshot.global_route, true);
    recordTrajectory(snapshot.trajectory, false);
    recordScan(snapshot.scan);
    recordMap(snapshot.map);
    if (snapshot.surface) {
      auto stamp = snapshot.surface->header.stamp_ns;
      if (stamp == 0) {
        stamp = headerStamp(snapshot.state.header);
      }
      if (stamp == 0) {
        stamp = eventStamp(0);
      }
      recordSurface(*snapshot.surface, stamp);
    }
    recordObstacles(snapshot.dynamic_obstacles, snapshot.state.header);
    if (!snapshot.esdf.points.empty()) {
      auto stamp = headerStamp(snapshot.esdf.header);
      if (stamp == 0) {
        stamp = eventStamp(0);
      }
      auto frame = frameName(snapshot.esdf.header.frame);
      if (frame == "unknown") {
        frame = frameName(snapshot.state.header.frame);
      }
      recordPointTopic(Topic::kEsdf, esdf_channel_, snapshot.esdf, frame, stamp,
                       kMaxPointCloudPoints);
    }
  }

  void NavigationRecorder::recordEvent(std::int64_t stamp_ns,
                                       std::string_view type,
                                       std::string_view detail, bool trigger) {
    const auto stamp = eventStamp(stamp_ns);
    std::ostringstream out;
    out << "{\"stamp_ns\":\"" << stamp << "\",\"type\":\"" << escapeJson(type)
        << "\",\"detail\":\"" << escapeJson(detail) << "\"}";
    submit(event_channel_, stamp, out.str());
    if (trigger) {
      auto_recorder_.markEvent(stamp);
    }
  }

  void NavigationRecorder::recordImu(
      const std::vector<core::ImuSample>& samples) {
    for (const auto& sample : samples) {
      auto stamp = headerStamp(sample.header);
      if (stamp == 0) {
        continue;
      }
      std::ostringstream out;
      out.imbue(std::locale::classic());
      out << "{\"stamp_ns\":\"" << sample.header.stamp_ns
          << "\",\"ax\":" << number(sample.acceleration.x())
          << ",\"ay\":" << number(sample.acceleration.y())
          << ",\"az\":" << number(sample.acceleration.z())
          << ",\"gx\":" << number(sample.angular_velocity.x())
          << ",\"gy\":" << number(sample.angular_velocity.y())
          << ",\"gz\":" << number(sample.angular_velocity.z()) << '}';
      submit(imu_channel_, stamp, out.str());
    }
  }
}  // namespace pure::app
