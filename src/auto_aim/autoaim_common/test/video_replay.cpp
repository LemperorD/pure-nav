#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#include <stdexcept>
#include <string>
#include <vector>

#include "autoaim_common/detector.hpp"
#include "autoaim_common/detector/neural_product.hpp"
#include "autoaim_common/tracker.hpp"
#include "config/yaml.hpp"
#include "frame_timeline.hpp"

namespace {
  using namespace pure::core;
  namespace fs = std::filesystem;
  using Clock = std::chrono::steady_clock;

  struct Options {
    fs::path input, output{"run/20261130/replay"}, camera, frame_info;
    std::string detector{"onnxruntime"}, tracker{"vehicle_ekf"};
    int max_frames{0}, stride{1}, output_width{1280};
    double time_scale{1};
  };

  Options parse(int argc, char** argv) {
    Options result;
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--help") {
        std::cout << "test_autoaim_video --input VIDEO_OR_DIR [--output DIR] "
                     "[--detector onnxruntime|openvino|cuda|CONFIG.yaml] "
                     "[--tracker vehicle_ekf|outpost|rune_small|rune_large] "
                     "[--frame-info V4_TXT] [--camera YAML] [--max-frames N] [--stride N] "
                     "[--output-width N] [--time-scale FACTOR]\n"
                     "Without --camera, geometry is APPROXIMATE (fx=fy=width). "
                     "No solver, camera driver or actuator is started.\n";
        std::exit(0);
      }
      if (++i == argc) {
        throw std::invalid_argument("missing option value: " + arg);
      }
      const std::string value = argv[i];
      if (arg == "--input") {
        result.input = value;
      } else if (arg == "--output") {
        result.output = value;
      } else if (arg == "--detector") {
        result.detector = value;
      } else if (arg == "--tracker") {
        result.tracker = value;
      } else if (arg == "--frame-info") {
        result.frame_info = value;
      } else if (arg == "--camera") {
        result.camera = value;
      } else if (arg == "--max-frames") {
        result.max_frames = std::stoi(value);
      } else if (arg == "--stride") {
        result.stride = std::stoi(value);
      } else if (arg == "--output-width") {
        result.output_width = std::stoi(value);
      } else if (arg == "--time-scale") {
        result.time_scale = std::stod(value);
      } else {
        throw std::invalid_argument("unknown option: " + arg);
      }
    }
    if (result.input.empty() || result.max_frames < 0 || result.stride < 1
        || result.output_width < 320 || result.output_width > 8192
        || !std::isfinite(result.time_scale) || result.time_scale <= 0
        || result.time_scale > 100) {
      throw std::invalid_argument("invalid replay options; see --help");
    }
    if (!result.frame_info.empty() && !fs::is_regular_file(result.input)) {
      throw std::invalid_argument("--frame-info requires a single video");
    }
    return result;
  }

  CameraModel cameraModel(const Options& options, int width, int height) {
    CameraModel camera;
    camera.calibrated = true;
    camera.intrinsics << width, 0, width / 2.0, 0, width, height / 2.0, 0, 0, 1;
    // Optical z forward/x right/y down -> fixed x forward/y left/z up.
    Eigen::Matrix3d rotation;
    rotation << 0, 0, 1, -1, 0, 0, 0, -1, 0;
    camera.camera_in_gimbal.orientation = rotation;
    if (!options.camera.empty()) {
      namespace cfg = pure::common::config;
      const auto root = cfg::load(options.camera);
      cfg::keys(root, {"width", "height", "fx", "fy", "cx", "cy", "distortion"},
                "replay.camera");
      if (cfg::value<int>(root, "width") != width
          || cfg::value<int>(root, "height") != height) {
        throw std::invalid_argument("calibration dimensions differ from video");
      }
      camera.intrinsics(0, 0) = cfg::number(root, "fx");
      camera.intrinsics(1, 1) = cfg::number(root, "fy");
      camera.intrinsics(0, 2) = cfg::value<double>(root, "cx");
      camera.intrinsics(1, 2) = cfg::value<double>(root, "cy");
      if (!camera.intrinsics.allFinite()) {
        throw std::invalid_argument("nonfinite camera intrinsics");
      }
      if (root["distortion"]) {
        camera.distortion = root["distortion"].as<std::vector<double>>();
      }
      const auto& d = camera.distortion;
      if ((!d.empty() && d.size() != 4 && d.size() != 5 && d.size() != 8
           && d.size() != 12 && d.size() != 14)
          || std::any_of(d.begin(), d.end(),
                         [](double x) { return !std::isfinite(x); })) {
        throw std::invalid_argument("invalid camera distortion coefficients");
      }
    }
    return camera;
  }

  double milliseconds(Clock::time_point begin) {
    return std::chrono::duration<double, std::milli>(Clock::now() - begin)
        .count();
  }

  double percentile(std::vector<double> values, double quantile) {
    if (values.empty()) {
      return 0;
    }
    std::sort(values.begin(), values.end());
    return values[static_cast<std::size_t>((values.size() - 1) * quantile)];
  }

  const char* trackingName(TrackingState state) {
    switch (state) {
      case TrackingState::kLost:
        return "lost";
      case TrackingState::kAcquiring:
        return "acquiring";
      case TrackingState::kTracking:
        return "tracking";
      case TrackingState::kPredicting:
        return "predicting";
    }
    return "unknown";
  }

  void text(cv::Mat& canvas, const std::string& value, int line) {
    const int y = 25 + 23 * line;
    cv::putText(canvas, value, {10, y}, cv::FONT_HERSHEY_SIMPLEX, 0.55,
                {0, 0, 0}, 3, cv::LINE_AA);
    cv::putText(canvas, value, {10, y}, cv::FONT_HERSHEY_SIMPLEX, 0.55,
                {240, 240, 240}, 1, cv::LINE_AA);
  }

  void drawTarget(cv::Mat& frame, const TargetState& target,
                  const CameraModel& camera, double scale) {
    const auto project = [&](const Vec3d& position) -> cv::Point {
      const Vec3d optical = camera.camera_in_gimbal.orientation.conjugate()
                          * position;
      if (optical.z() <= 0) {
        return {-100, -100};
      }
      std::vector<cv::Point3d> object{
          {optical.x(), optical.y(), optical.z()}
      };
      std::vector<cv::Point2d> pixels;
      cv::Mat k(3, 3, CV_64F);
      for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
          k.at<double>(r, c) = camera.intrinsics(r, c);
        }
      }
      cv::projectPoints(object, cv::Vec3d(), cv::Vec3d(), k, camera.distortion,
                        pixels);
      return {cvRound(pixels[0].x * scale), cvRound(pixels[0].y * scale)};
    };
    if (target.outpost) {
      const auto& state = *target.outpost;
      const auto center = project(state.center_position);
      cv::drawMarker(frame, center, {0, 255, 255}, cv::MARKER_CROSS, 15, 2);
      for (int face = 0; face < 3; ++face) {
        const auto point = project(state.armors[face].pose.position);
        const cv::Scalar color = state.observed_face_mask & (1u << face)
                                   ? cv::Scalar(0, 255, 0)
                                   : cv::Scalar(0, 160, 255);
        cv::line(frame, center, point, color);
        cv::circle(frame, point, 6, color, 2);
        cv::drawMarker(frame, project(state.predicted_positions[face]),
                       {255, 0, 255}, cv::MARKER_TILTED_CROSS, 12, 2);
      }
      std::ostringstream line;
      line << std::fixed << std::setprecision(2)
           << "OUTPOST omega=" << state.angular_speed_rps
           << "rad/s radius=" << state.radius_m << "m magenta=+"
           << state.horizon_s << "s (orange=unobserved)";
      text(frame, line.str(), 3);
      return;
    }
    if (target.rune) {
      const auto& state = *target.rune;
      const auto center = project(state.center_position);
      const auto point = project(target.pose.position);
      cv::drawMarker(frame, center, {0, 255, 255}, cv::MARKER_CROSS, 15, 2);
      cv::line(frame, center, point, {0, 255, 0});
      cv::circle(frame, point, 7, {0, 255, 0}, 2);
      cv::drawMarker(frame, project(state.predicted_position), {255, 0, 255},
                     cv::MARKER_TILTED_CROSS, 15, 2);
      std::ostringstream line;
      line << std::fixed << std::setprecision(3)
           << (state.large ? "LARGE RUNE" : "SMALL RUNE")
           << " omega=" << state.angular_speed_rps
           << " rms=" << state.fit_rms_rad << " ready=" << state.motion_ready
           << " magenta=+" << state.horizon_s << "s";
      text(frame, line.str(), 3);
      return;
    }
    if (!target.vehicle) {
      return;
    }
    const auto& vehicle = *target.vehicle;
    const auto center = project(vehicle.center_position);
    cv::drawMarker(frame, center, {0, 255, 255}, cv::MARKER_CROSS, 15, 2);
    for (int face = 0; face < 4; ++face) {
      const auto point = project(vehicle.armors[face].pose.position);
      const bool observed = vehicle.observed_face_mask & (1 << face);
      const cv::Scalar color = observed ? cv::Scalar(0, 255, 0)
                                        : cv::Scalar(0, 160, 255);
      cv::line(frame, center, point, color, 1);
      cv::circle(frame, point, 5, color, observed ? -1 : 1);
      cv::putText(frame, std::to_string(face), point, cv::FONT_HERSHEY_SIMPLEX,
                  0.5, color);
    }
    std::ostringstream line;
    line << std::fixed << std::setprecision(2) << "center(m) "
         << vehicle.center_position.transpose()
         << " omega=" << vehicle.yaw_rate_rps << "rad/s";
    text(frame, line.str(), 3);
    line.str("");
    line << "rA/rB=" << vehicle.geometry.radii_m[0] << "/"
         << vehicle.geometry.radii_m[1]
         << " dh=" << vehicle.geometry.height_difference_m
         << " ready=" << vehicle.geometry.all_ready
         << " (orange=unobserved estimate)";
    text(frame, line.str(), 4);
  }

  void replay(const fs::path& path, const Options& options, IDetector& detector,
              std::ofstream& summary) {
    cv::VideoCapture capture(path.string());
    if (!capture.isOpened()) {
      throw std::runtime_error("cannot open video: " + path.string());
    }
    const double fps = capture.get(cv::CAP_PROP_FPS);
    const int width = cvRound(capture.get(cv::CAP_PROP_FRAME_WIDTH));
    const int height = cvRound(capture.get(cv::CAP_PROP_FRAME_HEIGHT));
    if (!std::isfinite(fps) || fps <= 0 || width <= 0 || height <= 0) {
      throw std::runtime_error("invalid video metadata");
    }
    std::vector<pure::replay::FrameTime> timeline;
    double preview_fps = fps / options.stride;
    if (!options.frame_info.empty()) {
      std::ifstream info(options.frame_info);
      timeline = pure::replay::readTimeline(info);
      // The MP4 preview is constant-rate. CSV retains exact sample times.
      std::size_t count = 0;
      double first = 0, last = 0;
      for (std::size_t i = 0; i < timeline.size(); i += options.stride) {
        if (timeline[i].accepted) {
          last = timeline[i].elapsed;
          if (!count++) {
            first = last;
          }
        }
      }
      if (count > 1) {
        preview_fps = (count - 1) / (last - first) / options.time_scale;
      }
    }
    auto factory = pure::autoaim::makeTrackerFactoryFor(options.tracker);
    auto product = factory->createTypedProduct();
    product->init();
    auto* tracker = dynamic_cast<ITracker*>(product.get());
    const auto camera = cameraModel(options, width, height);
    const auto stem = options.output / path.stem();
    std::ofstream csv(stem.string() + ".csv");
    csv << "frame,time_s,detect_valid,detections,tracking,track_id,detect_ms,"
           "track_ms,cx,cy,cz,omega,rA,rB,dh,geometry_ready,observed_mask,"
           "special_kind,special_cx,special_cy,special_cz,special_omega,"
           "motion_ready,fit_rms_rad,predicted_x,predicted_y,predicted_z,"
           "outpost_mask,outpost_selected,z0_m,z1_m,z2_m,"
           "z0_var_m2,z1_var_m2,z2_var_m2\n";
    const double scale = std::min(1.0, double(options.output_width) / width);
    const cv::Size size((cvRound(width * scale) / 2) * 2,
                        (cvRound(height * scale) / 2) * 2);
    cv::VideoWriter writer(stem.string() + "_debug.mp4",
                           cv::VideoWriter::fourcc('m', 'p', '4', 'v'),
                           preview_fps, size);
    if (!writer.isOpened() || !csv) {
      throw std::runtime_error("cannot create replay outputs");
    }
    int frame_number = 0, processed = 0, detected = 0, invalid = 0;
    int tracking = 0, predicting = 0, geometry_ready = 0;
    std::map<int, int> classes;
    std::vector<double> detection_times, tracker_times;
    const auto begin = Clock::now();
    cv::Mat source;
    while (capture.read(source)) {
      const int index = frame_number++;
      if (!timeline.empty() && timeline.size() <= std::size_t(index)) {
        throw std::runtime_error("video longer than frame_info");
      }
      if (index % options.stride
          || (!timeline.empty() && !timeline[index].accepted)) {
        continue;
      }
      const double seconds = options.time_scale
          * (timeline.empty() ? index / fps : timeline[index].elapsed);
      if (!std::isfinite(seconds) || seconds > 9e9) {
        throw std::runtime_error("invalid replay time");
      }
      AutoAimInput input;
      input.image.header = {
          1000000000LL
              + static_cast<Timestamp>(seconds * 1e9),
          static_cast<std::uint64_t>(index + 1), 1, Frame::kCamera};
      input.image.width = width;
      input.image.height = height;
      input.image.stride_bytes = width * 3;
      input.image.format = PixelFormat::kBgr8;
      if (!source.isContinuous()) {
        source = source.clone();
      }
      input.image.pixels.assign(source.data, source.data + width * height * 3);
      input.camera = camera;
      input.observer.header = input.image.header;
      input.observer.header.frame = Frame::kOdom;
      input.observer.status = DataStatus::kValid;
      input.observer.gimbal.header = input.image.header;
      input.observer.gimbal.header.frame = Frame::kBase;
      input.observer.gimbal.status = DataStatus::kValid;
      auto tick = Clock::now();
      const auto detections = detector.detect(input.image);
      const double detect_ms = milliseconds(tick);
      tick = Clock::now();
      const auto target = tracker->track(input, detections);
      const double track_ms = milliseconds(tick);
      detection_times.push_back(detect_ms);
      tracker_times.push_back(track_ms);
      invalid += detections.status != DataStatus::kValid;
      detected += !detections.detections.empty();
      tracking += target.tracking == TrackingState::kTracking;
      predicting += target.tracking == TrackingState::kPredicting;
      cv::Mat canvas;
      cv::resize(source, canvas, size);
      for (const auto& detection : detections.detections) {
        ++classes[detection.class_id];
        std::vector<cv::Point> points;
        for (const auto& point : detection.keypoints) {
          points.emplace_back(cvRound(point.x * scale),
                              cvRound(point.y * scale));
          cv::circle(canvas, points.back(), 3, {255, 255, 0}, -1);
        }
        const auto& b = detection.bounding_box;
        cv::rectangle(
            canvas,
            cv::Rect(cvRound(b.x * scale), cvRound(b.y * scale),
                     cvRound(b.width * scale), cvRound(b.height * scale)),
            {255, 200, 0});
        if (!points.empty()) {
          cv::putText(canvas,
                      "id=" + std::to_string(detection.class_id)
                          + " color=" + std::to_string(detection.color_id),
                      points.front(), cv::FONT_HERSHEY_SIMPLEX, .45,
                      {255, 255, 255});
        }
      }
      text(canvas, path.filename().string() + " frame=" + std::to_string(index),
           0);
      text(canvas,
           std::string(trackingName(target.tracking))
               + " track=" + std::to_string(target.track_id)
               + " detect_ms=" + std::to_string(detect_ms).substr(0, 5),
           1);
      text(canvas,
           options.camera.empty()
               ? "APPROXIMATE GEOMETRY: uncalibrated K; static observer"
               : "CALIBRATED K; static observer assumed (no IMU replay)",
           2);
      drawTarget(canvas, target, camera, scale);
      writer.write(canvas);
      csv << index << ',' << std::setprecision(12) << seconds << ','
          << (detections.status == DataStatus::kValid) << ','
          << detections.detections.size() << ','
          << trackingName(target.tracking) << ',' << target.track_id << ','
          << detect_ms << ',' << track_ms;
      if (target.vehicle) {
        const auto& v = *target.vehicle;
        csv << ',' << v.center_position.x() << ',' << v.center_position.y()
            << ',' << v.center_position.z() << ',' << v.yaw_rate_rps << ','
            << v.geometry.radii_m[0] << ',' << v.geometry.radii_m[1] << ','
            << v.geometry.height_difference_m << ',' << v.geometry.all_ready
            << ',' << int(v.observed_face_mask);
        geometry_ready += v.geometry.all_ready;
      } else {
        csv << ",,,,,,,,,";
      }
      if (target.outpost) {
        const auto& state = *target.outpost;
        const auto& future = state.predicted_positions[state.selected_face];
        csv << ",outpost," << state.center_position.x() << ','
            << state.center_position.y() << ',' << state.center_position.z()
            << ',' << state.angular_speed_rps << ",1,," << future.x() << ','
            << future.y() << ',' << future.z();
      } else if (target.rune) {
        const auto& state = *target.rune;
        csv << ',' << (state.large ? "rune_large" : "rune_small") << ','
            << state.center_position.x() << ',' << state.center_position.y()
            << ',' << state.center_position.z() << ','
            << state.angular_speed_rps << ',' << state.motion_ready << ','
            << state.fit_rms_rad << ',' << state.predicted_position.x() << ','
            << state.predicted_position.y() << ','
            << state.predicted_position.z();
      } else {
        csv << ",,,,,,,,,,";
      }
      if (target.outpost) {
        const auto& model = *target.outpost;
        csv << ',' << model.observed_face_mask << ',' << model.selected_face;
        for (const auto& face : model.armors) {
          csv << ',' << face.pose.position.z();
        }
        for (const auto& face : model.armors) {
          csv << ',' << face.covariance(2, 2);
        }
      } else {
        csv << ",,,,,,,,";
      }
      csv << '\n';
      ++processed;
      if (options.max_frames && processed >= options.max_frames) {
        break;
      }
    }
    if (!timeline.empty() && timeline.size() != std::size_t(frame_number)
        && (!options.max_frames || processed < options.max_frames)) {
      throw std::runtime_error("video shorter than frame_info");
    }
    if (!processed) {
      throw std::runtime_error("video has no readable frames");
    }
    // 区分类别不匹配与跟踪器未收敛，保留用户显式选择的跟踪器。
    const bool only_outpost = classes.size() == 1 && classes.count(6);
    if (options.tracker == "vehicle_ekf" && only_outpost) {
      std::cerr << "[TRACKER_CLASS_MISMATCH] " << path.filename()
                << ": only class 6 observed; vehicle_ekf accepts 0..5. "
                   "Use --tracker outpost for class 6.\n";
    } else if (options.tracker == "outpost" && !classes.empty()
               && !classes.count(6)) {
      std::cerr << "[TRACKER_CLASS_MISMATCH] " << path.filename()
                << ": outpost requires class 6; none observed.\n";
    }
    const double elapsed = milliseconds(begin) / 1000;
    summary << std::quoted(path.filename().string()) << ',' << width << ','
            << height << ',' << fps << ',' << processed << ',' << invalid << ','
            << detected << ',' << tracking << ',' << predicting << ','
            << geometry_ready << ',' << percentile(detection_times, .5) << ','
            << percentile(detection_times, .95) << ','
            << percentile(tracker_times, .5) << ','
            << percentile(tracker_times, .95) << ',' << processed / elapsed
            << ',' << std::quoted(options.tracker) << ','
            << (options.camera.empty() ? "approximate" : "static_calibrated")
            << ',' << std::quoted([&] {
                 std::string ids;
                 for (const auto& item : classes) {
                   ids += std::to_string(item.first) + ":"
                        + std::to_string(item.second) + ";";
                 }
                 return ids;
               }())
            << "," << options.time_scale << "," << options.stride << ","
            << std::quoted(options.detector) << ","
            << (timeline.empty() ? "fps" : "frame_info_v4")
            << '\n';
    summary.flush();
    std::cout << path.filename() << " frames=" << processed
              << " detected=" << detected << " tracking=" << tracking
              << " invalid=" << invalid << " fps=" << processed / elapsed
              << std::endl;
    if (invalid) {
      throw std::runtime_error("inference failures recorded in replay");
    }
  }
}  // namespace

int main(int argc, char** argv) {
  try {
    cv::setNumThreads(1);
    const auto options = parse(argc, argv);
    fs::create_directories(options.output);
    auto factory = fs::is_regular_file(options.detector)
                     ? pure::autoaim::makeDetectorFactory(options.detector)
                     : pure::autoaim::makeDetectorFactoryFor(options.detector);
    auto product = factory->createTypedProduct();
    product->init();
    auto* detector = dynamic_cast<IDetector*>(product.get());
    std::vector<fs::path> videos;
    if (fs::is_directory(options.input)) {
      for (const auto& entry : fs::directory_iterator(options.input)) {
        if (entry.path().extension() == ".mp4"
            || entry.path().extension() == ".avi") {
          videos.push_back(entry.path());
        }
      }
    } else {
      videos.push_back(options.input);
    }
    std::sort(videos.begin(), videos.end());
    if (videos.empty()) {
      throw std::runtime_error("no videos found");
    }
    std::ofstream summary(options.output / "summary.csv");
    if (!summary) {
      throw std::runtime_error("cannot create summary");
    }
    summary << "file,width,height,source_fps,frames,invalid,detected_frames,"
               "tracking_frames,predicting_frames,geometry_ready_frames,"
               "detect_p50_ms,detect_p95_ms,track_p50_ms,track_p95_ms,"
               "pipeline_fps,tracker,calibration,class_counts,time_scale,"
               "stride,detector,time_source\n";
    for (const auto& path : videos) {
      replay(path, options, *detector, summary);
    }
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
