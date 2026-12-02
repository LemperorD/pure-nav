#include "autoaim_common/detector/neural_product.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace pure::autoaim::detail {
  NeuralDetector::NeuralDetector(Options options, EngineCreator creator)
      : options_(std::move(options)), creator_(creator) {
    detector::validate(options_.network);
    if (!creator_ || !std::isfinite(options_.frequency_hz)
        || options_.frequency_hz <= 0 || options_.frequency_hz > 10000) {
      throw std::invalid_argument(
          "invalid neural detector frequency or engine creator");
    }
  }

  void NeuralDetector::init() {
    engine_.reset();
    last_error_.clear();
    try {
      if (!std::filesystem::is_regular_file(options_.network.model_path)) {
        throw std::runtime_error("detector model unavailable: "
                                 + options_.network.model_path.string());
      }
      engine_ = creator_(options_.network);
      if (!engine_) {
        throw std::runtime_error("detector engine factory returned null");
      }
    } catch (const std::exception& error) {
      last_error_ = error.what();
      throw;
    }
  }

  double NeuralDetector::getFreq() const noexcept {
    return options_.frequency_hz;
  }

  const std::string& NeuralDetector::lastError() const noexcept {
    return last_error_;
  }

  core::DetectionFrame NeuralDetector::detect(const core::Image& image) {
    core::DetectionFrame frame;
    frame.header = image.header;
    frame.status = core::DataStatus::kInvalid;
    try {
      if (!engine_) {
        throw std::runtime_error("detector is not initialized");
      }
      const bool mono = image.format == core::PixelFormat::kMono8;
      const bool rgb = image.format == core::PixelFormat::kRgb8;
      const bool bgr = image.format == core::PixelFormat::kBgr8;
      const std::size_t channels = mono ? 1 : 3;
      // 先除法检查有效缓冲，避免 stride*height 在窄 size_t 平台溢出。
      if ((!mono && !rgb && !bgr) || image.width == 0 || image.height == 0
          || image.width
                 > static_cast<std::uint32_t>(std::numeric_limits<int>::max())
          || image.height
                 > static_cast<std::uint32_t>(std::numeric_limits<int>::max())
          || image.stride_bytes / channels < image.width
          || image.pixels.size() / image.stride_bytes < image.height) {
        throw std::invalid_argument("invalid detector image layout or buffer");
      }
      const detector::ImageView view{image.pixels.data(),
                                     static_cast<int>(image.width),
                                     static_cast<int>(image.height),
                                     image.stride_bytes,
                                     static_cast<int>(channels),
                                     bgr};
      const auto input = detector::preprocess(view, options_.network);
      const auto output = engine_->infer(input.tensor);
      const auto detections = detector::postprocess(output, input,
                                                    options_.network);
      for (const auto& detection : detections) {
        core::DetectResult result;
        result.kind = options_.network.model
                           == detector::ArmorModel::kRobotPilotsRuneV8
                        ? core::DetectionKind::kRune
                        : core::DetectionKind::kArmor;
        result.class_id = detection.class_id;
        result.color_id = detection.color_id;
        result.confidence = detection.confidence;
        double min_x = image.width, min_y = image.height, max_x = 0, max_y = 0;
        for (std::size_t i = 0; i < detection.point_count; ++i) {
          const auto& point = detection.points[i];
          result.keypoints.push_back({point[0], point[1]});
          min_x = std::min(min_x, point[0]);
          min_y = std::min(min_y, point[1]);
          max_x = std::max(max_x, point[0]);
          max_y = std::max(max_y, point[1]);
        }
        result.bounding_box = {min_x, min_y, max_x - min_x, max_y - min_y};
        frame.detections.push_back(std::move(result));
      }
      frame.status = core::DataStatus::kValid;
      last_error_.clear();
    } catch (const std::exception& error) {
      // 清除可能已转换的部分结果，不能把失败伪装成有效的空检测。
      frame.detections.clear();
      last_error_ = error.what();
    }
    return frame;
  }

  CudaDetector::CudaDetector(Options options)
      : NeuralDetector(std::move(options), detector::makeTensorRtEngine) {
  }
  OnnxRuntimeDetector::OnnxRuntimeDetector(Options options)
      : NeuralDetector(std::move(options), detector::makeOnnxRuntimeEngine) {
  }
  OpenVinoDetector::OpenVinoDetector(Options options)
      : NeuralDetector(std::move(options), detector::makeOpenVinoEngine) {
  }
}  // namespace pure::autoaim::detail
