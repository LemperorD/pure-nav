#include "autoaim_snapshot.hpp"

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

#include "debug_image.hpp"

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

    void jsonString(std::ostream& out, const std::string& text) {
      out << '"';
      for (const char ch : text) {
        if (ch == '"' || ch == '\\') {
          out << '\\' << ch;
        } else if (ch == '\n') {
          out << "\\n";
        } else if (static_cast<unsigned char>(ch) < 0x20) {
          out << ' ';
        } else {
          out << ch;
        }
      }
      out << '"';
    }

    void header(std::ostream& out, const core::DataHeader& value) {
      out << "\"stamp_ns\":\"" << value.stamp_ns << "\",\"session\":\""
          << value.session << "\",\"sequence\":\"" << value.sequence
          << "\",\"frame\":" << static_cast<int>(value.frame);
    }

  }  // namespace
  void writeAutoAimSnapshot(const std::filesystem::path& path,
                            const core::AutoAimInput& input,
                            const core::DetectionFrame& detections,
                            const core::TargetPrediction& prediction,
                            const core::AimSolution& solution,
                            double processing_ms, double detection_ms,
                            bool simulated, bool rendered,
                            const AutoAimSimulationTruth* truth,
                            const AutoAimDiagnostics* diagnostics) {
    const auto now = std::chrono::duration_cast<std::chrono::milliseconds>(
                         std::chrono::system_clock::now().time_since_epoch())
                         .count();
    const auto steady = std::chrono::duration_cast<std::chrono::nanoseconds>(
                            std::chrono::steady_clock::now().time_since_epoch())
                            .count();
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::setprecision(10)
        << "{\"version\":1,\"kind\":\"autoaim\",\"published_ms\":" << now;
    out << ",\"state_age_ms\":";
    number(out,
           std::max(0.0, (double(steady) - double(input.image.header.stamp_ns))
                             / 1e6));
    out << ",\"source\":\""
        << (simulated ? (rendered ? "simulation_gazebo_camera"
                                  : "simulation_virtual_camera")
                      : "device")
        << "\"";
    out << ",\"mode\":" << int(input.mode) << ",\"processing_ms\":";
    number(out, processing_ms);
    out << ",\"detection_ms\":";
    number(out, detection_ms);
    out << ",\"image\":{";
    header(out, input.image.header);
    std::size_t encoded_width = 0, encoded_height = 0;
    const auto debug_image = encodeDebugImage(input.image, &encoded_width,
                                              &encoded_height);
    out << ",\"data_url\":\"" << debug_image << "\"";
    out << ",\"width\":" << input.image.width
        << ",\"height\":" << input.image.height
        << ",\"encoded_width\":" << encoded_width
        << ",\"encoded_height\":" << encoded_height
        << ",\"calibrated\":" << (input.camera.calibrated ? "true" : "false")
        << "}";
    out << ",\"observer\":{\"status\":" << int(input.observer.status)
        << ",\"gimbal_status\":" << int(input.observer.gimbal.status)
        << ",\"yaw\":";
    number(out, input.observer.gimbal.yaw);
    out << ",\"pitch\":";
    number(out, input.observer.gimbal.pitch);
    out << "}";
    out << ",\"lidar_obstacles\":[";
    for (std::size_t i = 0;
         i < std::min<std::size_t>(16, input.lidar_obstacles.size()); ++i) {
      if (i) {
        out << ',';
      }
      const auto& obstacle = input.lidar_obstacles[i];
      out << "{\"track_id\":" << obstacle.track_id
          << ",\"confirmed\":" << (obstacle.confirmed ? "true" : "false")
          << ",\"position\":";
      vector(out, obstacle.position);
      out << ",\"velocity\":";
      vector(out, obstacle.velocity);
      out << ",\"radius_m\":";
      number(out, obstacle.radius_m);
      out << ",\"age_s\":";
      number(out, static_cast<double>(input.observer.header.stamp_ns
                                      - obstacle.header.stamp_ns)
                      * 1e-9);
      out << '}';
    }
    out << "]";
    if (truth) {
      out << ",\"oracle\":{\"target_position\":";
      vector(out, truth->target_position);
      out << ",\"angular_error_rad\":";
      number(out, truth->angular_error_rad);
      out << ",\"time_s\":";
      number(out, truth->time_s);
      if (truth->target_image_valid) {
        out << ",\"target_image_point\":[";
        number(out, truth->target_image_point.x);
        out << ',';
        number(out, truth->target_image_point.y);
        out << ']';
      }
      out << '}';
    }
    if (diagnostics) {
      out << ",\"diagnostics\":{\"vision_source\":";
      jsonString(out, diagnostics->vision_source);
      out << ",\"detector\":";
      jsonString(out, diagnostics->detector);
      out << ",\"enemy_team\":";
      jsonString(out, diagnostics->enemy_team);
      out << ",\"camera_available\":"
          << (diagnostics->camera_available ? "true" : "false")
          << ",\"received_frames\":" << diagnostics->received_frames
          << ",\"duplicate_frames\":" << diagnostics->duplicate_frames
          << ",\"stale_frames\":" << diagnostics->stale_frames
          << ",\"rejected_frames\":" << diagnostics->rejected_frames
          << ",\"brightness_p99\":";
      number(out, diagnostics->brightness_p99);
      out << ",\"brightness_std\":";
      number(out, diagnostics->brightness_std);
      out << ",\"low_brightness_frames\":" << diagnostics->low_brightness_frames
          << ",\"low_brightness_warning\":"
          << (diagnostics->low_brightness_warning ? "true" : "false")
          << ",\"startup_timeout\":"
          << (diagnostics->startup_timeout ? "true" : "false")
          << ",\"last_error\":";
      jsonString(out, diagnostics->last_error);
      out << '}';
    }
    out << ",\"detection_status\":" << int(detections.status)
        << ",\"detections\":[";
    for (std::size_t i = 0;
         i < std::min<std::size_t>(256, detections.detections.size()); ++i) {
      if (i) {
        out << ',';
      }
      const auto& d = detections.detections[i];
      out << "{\"class_id\":" << d.class_id << ",\"color_id\":" << d.color_id
          << ",\"kind\":" << int(d.kind) << ",\"confidence\":";
      number(out, d.confidence);
      out << ",\"box\":[";
      number(out, d.bounding_box.x);
      out << ',';
      number(out, d.bounding_box.y);
      out << ',';
      number(out, d.bounding_box.width);
      out << ',';
      number(out, d.bounding_box.height);
      out << "],\"keypoints\":[";
      for (std::size_t k = 0; k < std::min<std::size_t>(32, d.keypoints.size());
           ++k) {
        if (k) {
          out << ',';
        }
        out << '[';
        number(out, d.keypoints[k].x);
        out << ',';
        number(out, d.keypoints[k].y);
        out << ']';
      }
      out << "]}";
    }
    out << "],\"prediction\":{";
    header(out, prediction.header);
    out << ",\"track_id\":\"" << prediction.track_id
        << "\",\"tracking\":" << int(prediction.tracking)
        << ",\"valid_until_ns\":\"" << prediction.valid_until_ns
        << "\",\"confidence\":";
    number(out, prediction.confidence);
    out << ",\"lidar_assisted\":"
        << (prediction.lidar_assisted ? "true" : "false");
    out << ",\"points\":[";
    for (std::size_t i = 0;
         i < std::min<std::size_t>(201, prediction.points.size()); ++i) {
      if (i) {
        out << ',';
      }
      vector(out, prediction.points[i].pose.position);
    }
    out << " ]},\"solution\":{";
    header(out, solution.header);
    out << ",\"status\":" << int(solution.status)
        << ",\"control_mode\":" << int(solution.control_mode)
        << ",\"track_id\":\"" << solution.track_id << "\",\"valid_until_ns\":\""
        << solution.valid_until_ns << "\",\"yaw\":";
    number(out, solution.yaw_rad);
    out << ",\"pitch\":";
    number(out, solution.pitch_rad);
    out << ",\"yaw_rate\":";
    number(out, solution.yaw_rate_rps);
    out << ",\"pitch_rate\":";
    number(out, solution.pitch_rate_rps);
    out << ",\"flight_time_s\":";
    number(out, solution.flight_time_s);
    out << ",\"fire_authorized\":"
        << (solution.fire_authorized ? "true" : "false");
    out << "}}";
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
