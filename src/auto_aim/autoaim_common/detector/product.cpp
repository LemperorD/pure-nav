#include "autoaim_common/detector/product.hpp"

#include <cstdint>
#include <utility>
#include <vector>

#include "detector/color_detector.hpp"

namespace pure::autoaim::detail {

  ColorDetector::ColorDetector(Options options) : options_(options) {
  }

  void ColorDetector::init() {
    // 颜色检测无跨帧状态；参数已在工厂创建时校验。
  }

  double ColorDetector::getFreq() const noexcept {
    return options_.frequency_hz;
  }

  core::DetectionFrame ColorDetector::detect(const core::Image& image) {
    core::DetectionFrame result;
    result.header = image.header;
    result.status = core::DataStatus::kInvalid;

    std::size_t channels = 0;
    switch (image.format) {
      case core::PixelFormat::kMono8:
        channels = 1;
        break;
      case core::PixelFormat::kRgb8:
        channels = 3;
        break;
      case core::PixelFormat::kBgr8:
        channels = 3;
        break;
      default:
        return result;
    }
    const std::size_t width = image.width, height = image.height;
    if (width == 0 || height == 0 || image.stride_bytes < width * channels
        || image.pixels.size() < image.stride_bytes * height) {
      return result;
    }

    // RGB 直接借用；BGR/Mono 复制转换为连续 RGB，交给内核统一处理。
    std::vector<std::uint8_t> rgb_buffer;
    const std::uint8_t* rgb = nullptr;
    std::size_t stride = 0;
    if (image.format == core::PixelFormat::kRgb8) {
      rgb = image.pixels.data();
      stride = image.stride_bytes;
    } else {
      rgb_buffer.resize(width * height * 3);
      stride = width * 3;
      for (std::size_t y = 0; y < height; ++y) {
        const std::uint8_t* row = image.pixels.data() + y * image.stride_bytes;
        for (std::size_t x = 0; x < width; ++x) {
          std::uint8_t* dst = rgb_buffer.data() + (y * width + x) * 3;
          if (image.format == core::PixelFormat::kBgr8) {
            dst[0] = row[x * 3 + 2];
            dst[1] = row[x * 3 + 1];
            dst[2] = row[x * 3];
          } else {  // kMono8：三通道同值。
            dst[0] = dst[1] = dst[2] = row[x];
          }
        }
      }
      rgb = rgb_buffer.data();
    }

    detector::Options kernel_options;
    kernel_options.target_rgb = options_.target_rgb;
    kernel_options.tolerance = options_.tolerance;
    kernel_options.min_area = options_.min_area;
    kernel_options.max_detections = options_.max_detections;
    const auto blobs = detector::detect(rgb, width, height, stride,
                                        kernel_options);

    result.status = core::DataStatus::kValid;
    for (const auto& blob : blobs) {
      core::DetectResult detection;
      detection.bounding_box = {blob.x, blob.y, blob.width, blob.height};
      detection.confidence = blob.confidence;
      detection.class_id = 0;
      detection.keypoints.push_back({blob.center_x, blob.center_y});
      result.detections.push_back(std::move(detection));
    }
    return result;
  }

}  // namespace pure::autoaim::detail
