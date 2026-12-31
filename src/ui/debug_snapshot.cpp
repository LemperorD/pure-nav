#include "debug_snapshot.hpp"

#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <system_error>
#include <vector>

namespace pure::ui {
  namespace {
    void number(std::ostream& out, double value) {
      if (std::isfinite(value)) {
        out << value;
      } else {
        out << "null";
      }
    }

    template <class Vector>
    void vector(std::ostream& out, const Vector& value) {
      out << '[';
      number(out, value.x());
      out << ',';
      number(out, value.y());
      out << ',';
      number(out, value.z());
      out << ']';
    }

    void header(std::ostream& out, const core::DataHeader& value) {
      out << "\"stamp_ns\":\"" << value.stamp_ns << "\",\"session\":\""
          << value.session << "\",\"sequence\":\"" << value.sequence
          << "\",\"frame\":" << static_cast<int>(value.frame);
    }

    void route(std::ostream& out, const core::Trajectory& value) {
      out << '{';
      header(out, value.header);
      out << ",\"recovering\":" << (value.recovering ? "true" : "false")
          << ",\"status\":" << static_cast<int>(value.status)
          << ",\"valid_until_ns\":\"" << value.valid_until_ns
          << "\",\"task_id\":\"" << value.task_id << "\",\"points\":[";
      bool first = true;
      for (const auto& point : value.waypoints) {
        if (!first) {
          out << ',';
        }
        vector(out, point.pose.position);
        first = false;
      }
      out << "]}";
    }

    void escapedString(std::ostream& out, const std::string& text) {
      out << '"';
      for (unsigned char c : text) {
        if (c == '"' || c == '\\') {
          out << '\\' << static_cast<char>(c);
        } else if (c == '\n') {
          out << "\\n";
        } else if (c == '\r') {
          out << "\\r";
        } else if (c == '\t') {
          out << "\\t";
        } else if (c < 32 || c == 127) {
          out << ' ';
        } else {
          out << static_cast<char>(c);
        }
      }
      out << '"';
    }

    void cloud(std::ostream& out, const core::PointCloudMap& value,
               std::size_t max_points = 6000) {
      out << '{';
      header(out, value.header);
      out << ",\"points\":[";
      // 调试可视化点云采用均匀步长抽稀与毫米级紧凑精度，避免数十万点阻塞主循环。
      const auto prev_precision = out.precision();
      out << std::setprecision(5);
      const std::size_t count = value.points.size();
      const std::size_t stride = (max_points > 0 && count > max_points)
                                   ? (count + max_points - 1) / max_points
                                   : 1;
      bool first = true;
      for (std::size_t i = 0; i < count; i += stride) {
        if (!first) {
          out << ',';
        }
        vector(out, value.points[i].position);
        first = false;
      }
      out << std::setprecision(prev_precision);
      out << "]}";
    }
  }  // namespace

  void writeDebugSnapshot(const std::filesystem::path& path,
                          const core::NavigationState& state,
                          const core::PointCloudMap& map,
                          const core::Trajectory& global_route,
                          const core::Trajectory& trajectory,
                          const SnapshotExtras& extras) {
    const auto now = std::chrono::duration_cast<std::chrono::milliseconds>(
                         std::chrono::system_clock::now().time_since_epoch())
                         .count();
    const auto steady_ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count();
    const auto sampled_ns = extras.state_steady_ns.value_or(
        state.header.stamp_ns);
    const double state_age_ms = std::max(
        0.0, (static_cast<double>(steady_ns) - static_cast<double>(sampled_ns))
                 / 1e6);
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::setprecision(10) << "{\"version\":1,\"published_ms\":" << now
        << ",\"state_age_ms\":" << state_age_ms << ",\"state\":{";
    header(out, state.header);
    out << ",\"tracked_frame\":" << static_cast<int>(state.tracked_frame)
        << ",\"status\":" << static_cast<int>(state.state)
        << ",\"valid_until_ns\":\"" << state.valid_until_ns
        << "\",\"position\":";
    vector(out, state.pose.position);
    const auto& q = state.pose.orientation;
    out << ",\"orientation\":[";
    number(out, q.x());
    out << ',';
    number(out, q.y());
    out << ',';
    number(out, q.z());
    out << ',';
    number(out, q.w());
    out << "],\"velocity\":";
    vector(out, state.linear_velocity);
    out << "},\"map\":";
    cloud(out, map);
    out << ",\"scan\":";
    cloud(out, extras.scan);
    out << ",\"global_route\":";
    route(out, global_route);
    out << ",\"trajectory\":";
    route(out, trajectory);
    out << ",\"accepts_goals\":" << (extras.accepts_goals ? "true" : "false")
        << ",\"goal\":{\"task_id\":\"" << extras.goal.task_id
        << "\",\"task\":" << static_cast<int>(extras.goal.task)
        << ",\"status\":\"";
    // Status is an internal enum-like token, never arbitrary JSON text.
    for (const char c : extras.goal_status) {
      if ((c >= 'a' && c <= 'z') || c == '_') {
        out << c;
      }
    }
    out << "\",\"target\":";
    vector(out, extras.goal.target.position);
    out << "},\"occupancy\":{";
    const auto* volume = extras.occupancy.get();
    core::GridMap3D empty;
    const auto& g = volume ? *volume : empty;
    header(out, g.header);
    out << ",\"resolution_m\":";
    number(out, g.resolution_m);
    out << ",\"points\":[";
    bool first_voxel = true;
    const bool valid_volume =
        g.width && g.height && g.depth
        && g.width <= std::numeric_limits<std::size_t>::max() / g.height
        && g.width * g.height
               <= std::numeric_limits<std::size_t>::max() / g.depth
        && g.cells.size() == g.width * g.height * g.depth
        && g.origin.allFinite() && std::isfinite(g.resolution_m)
        && g.resolution_m > 0;
    if (valid_volume) {
      const auto count = std::count(g.cells.begin(), g.cells.end(),
                                    core::Occupancy::kOccupied);
      const auto stride = std::max<std::size_t>(1, (count + 19999) / 20000);
      std::size_t occupied = 0;
      for (std::size_t i = 0; i < g.cells.size(); ++i) {
        if (g.cells[i] != core::Occupancy::kOccupied || occupied++ % stride) {
          continue;
        }
        if (!first_voxel) {
          out << ',';
        }
        const core::Vec3d index(i % g.width, (i / g.width) % g.height,
                                i / (g.width * g.height));
        vector(
            out,
            (g.origin + (index.array() + .5).matrix() * g.resolution_m).eval());
        first_voxel = false;
      }
    }
    out << "]},\"surface\":{";
    const auto* surface = extras.surface.get();
    header(out, surface ? surface->header : core::DataHeader{});
    out << ",\"resolution_m\":";
    number(out, surface ? surface->resolution_m : 0);
    out << ",\"points\":[";
    if (surface && surface->valid()) {
      const auto stride = std::max<std::size_t>(
          1, (surface->cells.size() + 19999) / 20000);
      bool first = true;
      for (std::size_t i = 0; i < surface->cells.size(); i += stride) {
        const auto& cell = surface->cells[i];
        if (!std::isfinite(cell.ground_z)) {
          continue;
        }
        if (!first) {
          out << ',';
        }
        first = false;
        vector(out, core::Vec3d(
                        surface->origin.x
                            + (i % surface->width + .5) * surface->resolution_m,
                        surface->origin.y
                            + (i / surface->width + .5) * surface->resolution_m,
                        cell.ground_z));
      }
    }
    out << "],\"types\":[";
    if (surface && surface->valid()) {
      const auto stride = std::max<std::size_t>(
          1, (surface->cells.size() + 19999) / 20000);
      bool first = true;
      for (std::size_t i = 0; i < surface->cells.size(); i += stride) {
        if (!std::isfinite(surface->cells[i].ground_z)) {
          continue;
        }
        if (!first) {
          out << ',';
        }
        first = false;
        out << static_cast<int>(surface->cells[i].type);
      }
    }
    out << "]},\"esdf\":{";
    header(out, extras.esdf.header);
    out << ",\"points\":[";
    for (std::size_t i = 0; i < extras.esdf.points.size() && i < 20000; ++i) {
      if (i) {
        out << ',';
      }
      vector(out, extras.esdf.points[i].position);
    }
    out << "],\"distances_m\":[";
    for (std::size_t i = 0; i < extras.esdf.points.size() && i < 20000; ++i) {
      if (i) {
        out << ',';
      }
      number(out, extras.esdf.points[i].intensity);
    }
    out << "]},\"frames\":[";
    bool first_frame = true;
    for (const auto& frame : extras.frames) {
      if (!first_frame) {
        out << ',';
      }
      first_frame = false;
      out << "{\"name\":\"";
      for (const char c : frame.name) {
        if ((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_') {
          out << c;
        }
      }
      out << "\",\"position\":";
      vector(out, frame.pose.position);
      out << ",\"orientation\":[";
      const auto& rotation = frame.pose.orientation;
      number(out, rotation.x());
      out << ',';
      number(out, rotation.y());
      out << ',';
      number(out, rotation.z());
      out << ',';
      number(out, rotation.w());
      out << "]}";
    }
    out << "],\"dynamic_obstacles\":[";
    const std::size_t obs_limit = std::min<std::size_t>(
        extras.dynamic_obstacles.size(), 128);
    for (std::size_t i = 0; i < obs_limit; ++i) {
      const auto& obs = extras.dynamic_obstacles[i];
      if (i) {
        out << ',';
      }
      out << "{\"id\":" << obs.track_id << ",\"position\":";
      vector(out, obs.position);
      out << ",\"velocity\":";
      vector(out, obs.velocity);
      out << ",\"radius_m\":";
      number(out, obs.radius_m);
      out << ",\"confirmed\":" << (obs.confirmed ? "true" : "false")
          << ",\"source\":";
      escapedString(out, extras.dynamic_source);
      out << '}';
    }
    out << "],\"m_detector_points\":";
    cloud(out, extras.m_detector_points);
    out << ",\"robot_footprint\":{\"length_m\":";
    number(out, extras.robot_length_m);
    out << ",\"width_m\":";
    number(out, extras.robot_width_m);
    out << ",\"height_m\":";
    number(out, extras.robot_height_m);
    out << "},\"events\":[";
    const std::size_t ev_start = extras.events.size() > 64
                                   ? extras.events.size() - 64
                                   : 0;
    for (std::size_t i = ev_start; i < extras.events.size(); ++i) {
      const auto& ev = extras.events[i];
      if (i > ev_start) {
        out << ',';
      }
      out << "{\"timestamp_ms\":" << ev.timestamp_ms << ",\"level\":";
      escapedString(out, ev.level);
      out << ",\"component\":";
      escapedString(out, ev.component);
      out << ",\"message\":";
      escapedString(out, ev.message);
      out << '}';
    }
    out << "]}\n";
    const auto payload = out.str();

    if (!path.parent_path().empty()) {
      std::filesystem::create_directories(path.parent_path());
    }
    // 临时文件与目标位于同一目录，读者只能看到完整旧帧或完整新帧。
    auto pattern = path.string() + ".XXXXXX";
    std::vector<char> name(pattern.begin(), pattern.end());
    name.push_back('\0');
    int fd = mkstemp(name.data());
    if (fd < 0) {
      throw std::system_error(errno, std::generic_category(),
                              "snapshot create");
    }
    try {
      std::size_t offset = 0;
      while (offset < payload.size()) {
        const auto count = write(fd, payload.data() + offset,
                                 payload.size() - offset);
        if (count < 0 && errno == EINTR) {
          continue;
        }
        if (count <= 0) {
          throw std::system_error(errno, std::generic_category(),
                                  "snapshot write");
        }
        offset += static_cast<std::size_t>(count);
      }
      const auto result = close(fd);
      fd = -1;
      if (result != 0) {
        throw std::system_error(errno, std::generic_category(),
                                "snapshot close");
      }
      std::filesystem::rename(name.data(), path);
    } catch (...) {
      if (fd >= 0) {
        close(fd);
      }
      unlink(name.data());
      throw;
    }
  }
}  // namespace pure::ui
