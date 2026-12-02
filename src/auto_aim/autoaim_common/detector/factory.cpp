#include <cmath>
#include <memory>
#include <stdexcept>

#include "autoaim_common/detector.hpp"
#include "autoaim_common/detector/neural_product.hpp"
#include "autoaim_common/detector/product.hpp"
#include "autoaim_common/factory_detail.hpp"
#include "config/yaml.hpp"

namespace pure::autoaim {
  namespace cfg = common::config;

  namespace {
    template <typename Product>
    std::unique_ptr<core::IAutoAimFactory> networkFactory(
        const detail::NeuralDetector::Options& options) {
      return std::make_unique<core::AutoAimFactory<Product>>(
          [options] { return std::make_unique<Product>(options); });
    }

    std::unique_ptr<core::IAutoAimFactory> readNetworkFactory(
        const YAML::Node& root, const std::filesystem::path& path,
        const std::string& name) {
      const auto algorithm = name.rfind("rune_", 0) == 0 ? name.substr(5)
                                                         : name;
      cfg::keys(root,
                {"version", "algorithm", "frequency_hz", "model_path",
                 "model_format", "input_width", "input_height", "input_scale",
                 "confidence_threshold", "nms_threshold", "max_detections",
                 "target_color", "device", "device_id", "num_threads",
                 "keypoint_threshold", "rune_nms_distance_px"},
                "network detector");
      detail::NeuralDetector::Options options;
      options.frequency_hz = cfg::number(root, "frequency_hz");
      detail::checkFrequency(options.frequency_hz, "detector");
      auto& network = options.network;
      network.model_path = cfg::resolve(
          path, cfg::value<std::string>(root, "model_path"));
      const auto format = cfg::value<std::string>(root, "model_format");
      if (format == "robotpilots_v5") {
        network.model = detector::ArmorModel::kRobotPilotsV5;
      } else if (format == "robotpilots_v8") {
        network.model = detector::ArmorModel::kRobotPilotsV8;
      } else if (format == "robotpilots_rune_v8") {
        network.model = detector::ArmorModel::kRobotPilotsRuneV8;
      } else {
        throw std::invalid_argument("unsupported armor model_format: "
                                    + format);
      }
      if (root["keypoint_threshold"]) {
        network.keypoint_threshold = cfg::number(root, "keypoint_threshold",
                                                 true);
      }
      if (root["rune_nms_distance_px"]) {
        network.rune_nms_distance_px = cfg::number(root,
                                                   "rune_nms_distance_px");
      }
      network.input_width = cfg::value<int>(root, "input_width");
      network.input_height = cfg::value<int>(root, "input_height");
      network.input_scale = cfg::number(root, "input_scale");
      network.confidence_threshold = cfg::number(root, "confidence_threshold");
      network.nms_threshold = cfg::number(root, "nms_threshold");
      network.max_detections = cfg::count(root, "max_detections");
      network.target_color = cfg::value<int>(root, "target_color");
      if (algorithm == "cuda") {
        network.device_id = cfg::value<int>(root, "device_id");
        if (root["device"] || root["num_threads"]) {
          throw std::invalid_argument(
              "cuda accepts device_id, not device or num_threads");
        }
      } else if (algorithm == "onnxruntime") {
        network.num_threads = cfg::value<int>(root, "num_threads");
        if (root["device"] || root["device_id"]) {
          throw std::invalid_argument(
              "onnxruntime CPU accepts num_threads only");
        }
      } else {
        network.device = cfg::value<std::string>(root, "device");
        if (root["device_id"] || root["num_threads"]) {
          throw std::invalid_argument("openvino accepts device only");
        }
      }
      detector::validate(network);
      if (algorithm == "cuda") {
        return networkFactory<detail::CudaDetector>(options);
      }
      if (algorithm == "onnxruntime") {
        return networkFactory<detail::OnnxRuntimeDetector>(options);
      }
      return networkFactory<detail::OpenVinoDetector>(options);
    }
  }  // namespace

  std::filesystem::path defaultDetectorConfigPath(
      const std::string& algorithm) {
    if (algorithm != "color_detector" && algorithm != "cuda"
        && algorithm != "onnxruntime" && algorithm != "openvino"
        && algorithm != "rune_onnxruntime" && algorithm != "rune_openvino"
        && algorithm != "rune_cuda") {
      throw std::invalid_argument("unknown detector algorithm: " + algorithm);
    }
    return cfg::moduleFile(std::filesystem::path(PURE_NAV_AUTOAIM_ROOT)
                           / "detector" / "backends" / algorithm);
  }

  std::unique_ptr<core::IAutoAimFactory> makeDetectorFactoryFor(
      const std::string& algorithm) {
    const auto path = defaultDetectorConfigPath(algorithm);
    const auto root = cfg::load(path);
    if (cfg::value<std::string>(root, "algorithm") != algorithm) {
      throw std::invalid_argument(
          "detector config belongs to another algorithm: " + path.string());
    }
    return makeDetectorFactory(path);
  }

  std::unique_ptr<core::IAutoAimFactory> makeDetectorFactory(
      const std::filesystem::path& path) {
    try {
      const auto root = cfg::load(path);
      const auto algorithm = cfg::value<std::string>(root, "algorithm");
      if (cfg::value<int>(root, "version") != 1) {
        throw std::invalid_argument("unsupported detector version");
      }
      if (algorithm == "cuda" || algorithm == "onnxruntime"
          || algorithm == "openvino" || algorithm == "rune_onnxruntime"
          || algorithm == "rune_openvino" || algorithm == "rune_cuda") {
        return readNetworkFactory(root, path, algorithm);
      }
      cfg::keys(root,
                {"version", "algorithm", "frequency_hz", "target_rgb",
                 "tolerance", "min_area", "max_detections"},
                "detector");
      if (cfg::value<int>(root, "version") != 1
          || cfg::value<std::string>(root, "algorithm") != "color_detector") {
        throw std::invalid_argument(
            "unsupported detector version or algorithm");
      }
      detail::ColorDetector::Options options;
      options.frequency_hz = cfg::number(root, "frequency_hz");
      detail::checkFrequency(options.frequency_hz, "detector");
      options.target_rgb = detail::readVector3(root, "target_rgb");
      for (const double channel : options.target_rgb) {
        if (channel < 0 || channel > 255) {
          throw std::invalid_argument(
              "target_rgb channels must be within [0,255]");
        }
      }
      options.tolerance = cfg::number(root, "tolerance");
      if (options.tolerance > 255 * std::sqrt(3.0)) {
        throw std::invalid_argument("tolerance exceeds the RGB cube diagonal");
      }
      options.min_area = cfg::count(root, "min_area");
      options.max_detections = cfg::count(root, "max_detections");
      return std::make_unique<core::AutoAimFactory<detail::ColorDetector>>(
          [options] {
            return std::make_unique<detail::ColorDetector>(options);
          });
    } catch (const YAML::Exception& error) {
      throw std::invalid_argument(path.string() + ": " + error.what());
    }
  }

}  // namespace pure::autoaim
