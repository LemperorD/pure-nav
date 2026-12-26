#include <memory>
#include <stdexcept>

#include "autoaim_common/factory_detail.hpp"
#include "autoaim_common/tracker.hpp"
#include "autoaim_common/tracker/product.hpp"
#include "autoaim_common/tracker/special_product.hpp"
#include "autoaim_common/tracker/vehicle_product.hpp"
#include "config/yaml.hpp"

namespace pure::autoaim {
  namespace cfg = common::config;

  namespace {
    std::unique_ptr<core::IAutoAimFactory> specialFactory(
        const YAML::Node& root) {
      cfg::keys(root,
                {"version", "algorithm", "frequency_hz", "max_prediction_s",
                 "min_confidence", "max_reprojection_error_px",
                 "prediction_horizon_s", "min_tracking_frames", "armor_size_m",
                 "outpost", "rune", "motion"},
                "special tracker");
      if (cfg::value<int>(root, "version") != 1) {
        throw std::invalid_argument("unsupported special tracker version");
      }
      detail::SpecialTracker::Options options;
      const auto algorithm = cfg::value<std::string>(root, "algorithm");
      options.kind = algorithm == "outpost"
                       ? detail::SpecialTracker::Kind::kOutpost
                   : algorithm == "rune_small"
                       ? detail::SpecialTracker::Kind::kSmallRune
                       : detail::SpecialTracker::Kind::kLargeRune;
      options.motion.large = options.kind
                          == detail::SpecialTracker::Kind::kLargeRune;
      options.frequency_hz = cfg::number(root, "frequency_hz");
      options.max_prediction_s = cfg::number(root, "max_prediction_s");
      options.min_confidence = cfg::number(root, "min_confidence", true);
      options.max_reprojection_error_px = cfg::number(
          root, "max_reprojection_error_px");
      options.prediction_horizon_s = cfg::number(root, "prediction_horizon_s",
                                                 true);
      options.min_tracking_frames = cfg::count(root, "min_tracking_frames");
      if (options.kind == detail::SpecialTracker::Kind::kOutpost) {
        if (root["rune"] || root["motion"]) {
          throw std::invalid_argument(
              "outpost does not accept rune/motion parameters");
        }
        options.armor_size_m = detail::readVector2(root, "armor_size_m");
        const auto f = root["outpost"];
        cfg::keys(
            f,
            {"radius_m", "position_std_m", "yaw_std_rad", "center_process_std",
             "angular_acceleration_std", "gate_distance_m", "gate_yaw_rad",
             "max_speed_rps", "height_offset_std_m"},
            "special tracker.outpost");
        options.outpost.height_offset_std_m =
            f["height_offset_std_m"] ? cfg::number(f, "height_offset_std_m")
                                     : 0.0;
        options.outpost.radius_m = cfg::number(f, "radius_m");
        options.outpost.position_std_m = cfg::number(f, "position_std_m");
        options.outpost.yaw_std_rad = cfg::number(f, "yaw_std_rad");
        options.outpost.center_process_std = cfg::number(f,
                                                         "center_process_std");
        options.outpost.angular_acceleration_std = cfg::number(
            f, "angular_acceleration_std");
        options.outpost.gate_distance_m = cfg::number(f, "gate_distance_m");
        options.outpost.gate_yaw_rad = cfg::number(f, "gate_yaw_rad");
        options.outpost.max_speed_rps = cfg::number(f, "max_speed_rps");
      } else {
        if (root["outpost"] || root["armor_size_m"]) {
          throw std::invalid_argument(
              "rune does not accept outpost parameters");
        }
        const auto r = root["rune"];
        cfg::keys(r,
                  {"radius_m", "half_width_m", "half_height_m", "center_gate_m",
                   "radius_gate_m"},
                  "special tracker.rune");
        options.rune_radius_m = cfg::number(r, "radius_m");
        options.rune_half_width_m = cfg::number(r, "half_width_m");
        options.rune_half_height_m = cfg::number(r, "half_height_m");
        options.center_gate_m = cfg::number(r, "center_gate_m");
        options.radius_gate_m = cfg::number(r, "radius_gate_m");
        const auto m = root["motion"];
        cfg::keys(m,
                  {"window_s", "min_span_s", "min_frequency_rps",
                   "max_frequency_rps", "max_residual_rad", "max_speed_rps"},
                  "special tracker.motion");
        options.motion.window_s = cfg::number(m, "window_s");
        options.motion.min_span_s = cfg::number(m, "min_span_s");
        options.motion.min_frequency_rps = cfg::number(m, "min_frequency_rps");
        options.motion.max_frequency_rps = cfg::number(m, "max_frequency_rps");
        options.motion.max_residual_rad = cfg::number(m, "max_residual_rad");
        options.motion.max_speed_rps = cfg::number(m, "max_speed_rps");
      }
      const detail::SpecialTracker validated(options);
      return std::make_unique<core::AutoAimFactory<detail::SpecialTracker>>(
          [options] {
            return std::make_unique<detail::SpecialTracker>(options);
          });
    }

    std::unique_ptr<core::IAutoAimFactory> vehicleFactory(
        const YAML::Node& root) {
      cfg::keys(root,
                {"version", "algorithm", "frequency_hz", "small_armor_size_m",
                 "large_armor_size_m", "large_class_ids",
                 "max_reprojection_error_px", "min_confidence",
                 "max_prediction_s", "min_tracking_frames", "filter"},
                "vehicle tracker");
      if (cfg::value<int>(root, "version") != 1) {
        throw std::invalid_argument("unsupported vehicle tracker version");
      }
      detail::VehicleEkfTracker::Options options;
      options.frequency_hz = cfg::number(root, "frequency_hz");
      options.small_armor_size_m = detail::readVector2(root,
                                                       "small_armor_size_m");
      options.large_armor_size_m = detail::readVector2(root,
                                                       "large_armor_size_m");
      if (!root["large_class_ids"].IsSequence()) {
        throw std::invalid_argument("large_class_ids must be a sequence");
      }
      options.large_class_ids.clear();
      for (const auto& value : root["large_class_ids"]) {
        options.large_class_ids.push_back(value.as<int>());
      }
      options.max_reprojection_error_px = cfg::number(
          root, "max_reprojection_error_px");
      options.min_confidence = cfg::number(root, "min_confidence", true);
      options.max_prediction_s = cfg::number(root, "max_prediction_s");
      options.min_tracking_frames = cfg::count(root, "min_tracking_frames");
      const auto filter = root["filter"];
      cfg::keys(
          filter,
          {"initial_radius_m", "initial_radius_std_m", "initial_height_std_m",
           "acceleration_std", "angular_acceleration_std",
           "geometry_process_std", "position_std_m", "yaw_std_rad",
           "gate_distance_m", "gate_yaw_rad", "gate_mahalanobis_sq",
           "min_radius_m", "max_radius_m", "max_height_difference_m",
           "radius_ready_std_m", "height_ready_std_m",
           "min_geometry_observations"},
          "vehicle tracker.filter");
      auto& f = options.filter;
      f.initial_radius_m = cfg::number(filter, "initial_radius_m");
      f.initial_radius_std_m = cfg::number(filter, "initial_radius_std_m");
      f.initial_height_std_m = cfg::number(filter, "initial_height_std_m");
      f.acceleration_std = cfg::number(filter, "acceleration_std");
      f.angular_acceleration_std = cfg::number(filter,
                                               "angular_acceleration_std");
      f.geometry_process_std = cfg::number(filter, "geometry_process_std",
                                           true);
      f.position_std_m = cfg::number(filter, "position_std_m");
      f.yaw_std_rad = cfg::number(filter, "yaw_std_rad");
      f.gate_distance_m = cfg::number(filter, "gate_distance_m");
      f.gate_yaw_rad = cfg::number(filter, "gate_yaw_rad");
      f.gate_mahalanobis_sq = cfg::number(filter, "gate_mahalanobis_sq");
      f.min_radius_m = cfg::number(filter, "min_radius_m");
      f.max_radius_m = cfg::number(filter, "max_radius_m");
      f.max_height_difference_m = cfg::number(filter,
                                              "max_height_difference_m");
      f.radius_ready_std_m = cfg::number(filter, "radius_ready_std_m");
      f.height_ready_std_m = cfg::number(filter, "height_ready_std_m");
      f.min_geometry_observations = cfg::count(filter,
                                               "min_geometry_observations");
      // 工厂阶段完整校验交叉约束；配置检查不需要初始化设备。
      const detail::VehicleEkfTracker validated(options);
      return std::make_unique<core::AutoAimFactory<detail::VehicleEkfTracker>>(
          [options] {
            return std::make_unique<detail::VehicleEkfTracker>(options);
          });
    }
  }  // namespace

  std::filesystem::path defaultTrackerConfigPath(const std::string& algorithm) {
    if (algorithm != "constant_velocity" && algorithm != "vehicle_ekf"
        && algorithm != "outpost" && algorithm != "rune_small"
        && algorithm != "rune_large") {
      throw std::invalid_argument("unknown tracker algorithm: " + algorithm);
    }
    return cfg::moduleFile(std::filesystem::path(PURE_NAV_AUTOAIM_ROOT)
                           / "tracker" / "backends" / algorithm);
  }

  std::unique_ptr<core::IAutoAimFactory> makeTrackerFactoryFor(
      const std::string& algorithm) {
    const auto path = defaultTrackerConfigPath(algorithm);
    const auto root = cfg::load(path);
    if (cfg::value<std::string>(root, "algorithm") != algorithm) {
      throw std::invalid_argument(
          "tracker config belongs to another algorithm: " + path.string());
    }
    return makeTrackerFactory(path);
  }

  std::unique_ptr<core::IAutoAimFactory> makeTrackerFactory(
      const std::filesystem::path& path) {
    try {
      const auto root = cfg::load(path);
      const auto name = cfg::value<std::string>(root, "algorithm");
      if (name == "outpost" || name == "rune_small" || name == "rune_large") {
        return specialFactory(root);
      }
      if (cfg::value<std::string>(root, "algorithm") == "vehicle_ekf") {
        return vehicleFactory(root);
      }
      cfg::keys(root,
                {"version", "algorithm", "frequency_hz", "target_size_m",
                 "max_prediction_s", "process_noise", "measurement_noise",
                 "gate_distance_m", "min_confidence", "lidar_assist"},
                "tracker");
      if (cfg::value<int>(root, "version") != 1
          || cfg::value<std::string>(root, "algorithm")
                 != "constant_velocity") {
        throw std::invalid_argument("unsupported tracker version or algorithm");
      }
      detail::ConstantVelocityTracker::Options options;
      options.frequency_hz = cfg::number(root, "frequency_hz");
      detail::checkFrequency(options.frequency_hz, "tracker");
      options.target_size_m = detail::readVector2(root, "target_size_m");
      options.max_prediction_s = cfg::number(root, "max_prediction_s");
      if (options.max_prediction_s > 60) {
        throw std::invalid_argument("max_prediction_s exceeds 60 s");
      }
      options.process_noise = cfg::number(root, "process_noise");
      options.measurement_noise = cfg::number(root, "measurement_noise");
      options.gate_distance_m = cfg::number(root, "gate_distance_m");
      options.min_confidence = cfg::value<double>(root, "min_confidence");
      if (options.min_confidence < 0 || options.min_confidence > 1) {
        throw std::invalid_argument("min_confidence must be within [0,1]");
      }
      if (root["lidar_assist"]) {
        const auto lidar = root["lidar_assist"];
        cfg::keys(lidar,
                  {"enabled", "max_age_s", "association_gate_m",
                   "velocity_noise_mps", "max_hold_s"},
                  "tracker.lidar_assist");
        options.lidar_assist = cfg::value<bool>(lidar, "enabled");
        options.lidar_max_age_s = cfg::number(lidar, "max_age_s");
        options.lidar_association_gate_m = cfg::number(lidar,
                                                       "association_gate_m");
        options.lidar_velocity_noise_mps = cfg::number(lidar,
                                                       "velocity_noise_mps");
        options.lidar_max_hold_s = cfg::number(lidar, "max_hold_s");
        if (options.lidar_max_age_s <= 0 || options.lidar_max_age_s > 2
            || options.lidar_association_gate_m <= 0
            || options.lidar_association_gate_m > 5
            || options.lidar_velocity_noise_mps <= 0
            || options.lidar_velocity_noise_mps > 5
            || options.lidar_max_hold_s <= 0 || options.lidar_max_hold_s > 60) {
          throw std::invalid_argument("lidar assist bounds are invalid");
        }
      }
      return std::make_unique<
          core::AutoAimFactory<detail::ConstantVelocityTracker>>([options] {
        return std::make_unique<detail::ConstantVelocityTracker>(options);
      });
    } catch (const YAML::Exception& error) {
      throw std::invalid_argument(path.string() + ": " + error.what());
    }
  }

}  // namespace pure::autoaim
