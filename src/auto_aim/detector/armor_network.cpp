#include "detector/armor_network.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

namespace pure::autoaim::detector {
  namespace {
    std::array<double, 4> bounds(const ArmorDetection& detection) {
      std::array<double, 4> box{detection.points[0][0], detection.points[0][1],
                                detection.points[0][0], detection.points[0][1]};
      for (std::size_t i = 0; i < detection.point_count; ++i) {
        const auto& p = detection.points[i];
        box[0] = std::min(box[0], p[0]);
        box[1] = std::min(box[1], p[1]);
        box[2] = std::max(box[2], p[0]);
        box[3] = std::max(box[3], p[1]);
      }
      return box;
    }

    double iou(const ArmorDetection& a, const ArmorDetection& b) {
      const auto x = bounds(a), y = bounds(b);
      const double intersection =
          std::max(0.0, std::min(x[2], y[2]) - std::max(x[0], y[0]))
          * std::max(0.0, std::min(x[3], y[3]) - std::max(x[1], y[1]));
      const double total = (x[2] - x[0]) * (x[3] - x[1])
                         + (y[2] - y[0]) * (y[3] - y[1]) - intersection;
      return total > 0 ? intersection / total : 0;
    }
  }  // namespace

  void validate(const NetworkOptions& options) {
    if (options.model_path.empty() || options.input_width < 1
        || options.input_width > 8192 || options.input_height < 1
        || options.input_height > 8192 || options.device.empty()
        || options.device_id < 0 || options.num_threads < 1
        || options.num_threads > 1024 || options.max_detections < 1
        || options.max_detections > 10000 || options.target_color < -1
        || options.target_color > 2 || !std::isfinite(options.input_scale)
        || options.input_scale <= 0 || options.input_scale > 1
        || !std::isfinite(options.confidence_threshold)
        || options.confidence_threshold <= 0
        || options.confidence_threshold >= 1
        || (options.model == ArmorModel::kRobotPilotsRuneV8
            && options.target_color != -1)
        || !std::isfinite(options.keypoint_threshold)
        || options.keypoint_threshold < 0 || options.keypoint_threshold > 1
        || !std::isfinite(options.rune_nms_distance_px)
        || options.rune_nms_distance_px <= 0
        || !std::isfinite(options.nms_threshold) || options.nms_threshold <= 0
        || options.nms_threshold > 1
        || (options.model != ArmorModel::kRobotPilotsV5
            && options.model != ArmorModel::kRobotPilotsV8
            && options.model != ArmorModel::kRobotPilotsRuneV8)) {
      throw std::invalid_argument("invalid armor network options");
    }
  }

  std::size_t elementCount(const std::vector<std::int64_t>& shape) {
    if (shape.empty()) {
      throw std::invalid_argument("empty tensor shape");
    }
    std::size_t count = 1;
    for (const auto dim : shape) {
      if (dim < 1
          || static_cast<std::uint64_t>(dim)
                 > std::numeric_limits<std::size_t>::max() / sizeof(float)
                       / count) {
        throw std::invalid_argument("invalid or overflowing tensor shape");
      }
      count *= static_cast<std::size_t>(dim);
    }
    return count;
  }

  void validateInputShape(const std::vector<std::int64_t>& shape,
                          const NetworkOptions& options) {
    const std::vector<std::int64_t> expected{1, 3, options.input_height,
                                             options.input_width};
    if (shape.size() != expected.size()) {
      throw std::invalid_argument("model input must be NCHW batch=1");
    }
    for (std::size_t i = 0; i < shape.size(); ++i) {
      if (shape[i] >= 0 && shape[i] != expected[i]) {
        throw std::invalid_argument(
            "model input shape differs from detector config");
      }
    }
  }

  void validateOutputShape(const std::vector<std::int64_t>& shape,
                           ArmorModel model) {
    if (shape.size() != 3 || shape[0] != 1
        || (model == ArmorModel::kRobotPilotsV5 && shape[2] != 22)
        || (model == ArmorModel::kRobotPilotsV8 && shape[1] != 21)
        || (model == ArmorModel::kRobotPilotsRuneV8 && shape[1] != 18)) {
      throw std::invalid_argument(
          "expected RobotPilots V5 [1,N,22], V8 [1,21,N] or rune [1,18,N]");
    }
    (void)elementCount(shape);
  }

  NetworkInput preprocess(const ImageView& image,
                          const NetworkOptions& options) {
    if (!image.data || image.width < 1 || image.height < 1
        || (image.channels != 1 && image.channels != 3)
        || image.stride
               < static_cast<std::size_t>(image.width) * image.channels) {
      throw std::invalid_argument("invalid input image layout");
    }
    NetworkInput result;
    result.origin_width = image.width;
    result.origin_height = image.height;
    result.scale = std::min(
        static_cast<double>(options.input_width) / image.width,
        static_cast<double>(options.input_height) / image.height);
    const int width = static_cast<int>(std::round(image.width * result.scale));
    const int height = static_cast<int>(
        std::round(image.height * result.scale));
    if (width < 1 || height < 1) {
      throw std::invalid_argument("input image aspect ratio is too extreme");
    }
    result.pad_x = (options.input_width - width) / 2;
    result.pad_y = (options.input_height - height) / 2;

    // 与上游一致：先在 uint8 域双线性缩放，使用 124
    // 居中填充，再按模型契约缩放像素。
    cv::Mat source(image.height, image.width,
                   CV_MAKETYPE(CV_8U, image.channels),
                   const_cast<std::uint8_t*>(image.data), image.stride);
    cv::Mat rgb;
    if (image.channels == 1) {
      cv::cvtColor(source, rgb, cv::COLOR_GRAY2RGB);
    } else if (image.bgr) {
      cv::cvtColor(source, rgb, cv::COLOR_BGR2RGB);
    } else {
      rgb = source;
    }
    cv::Mat resized;
    cv::resize(rgb, resized, cv::Size(width, height), 0, 0, cv::INTER_LINEAR);
    result.tensor.shape = {1, 3, options.input_height, options.input_width};
    result.tensor.values.assign(elementCount(result.tensor.shape),
                                static_cast<float>(124 * options.input_scale));
    const std::size_t plane = static_cast<std::size_t>(options.input_width)
                            * options.input_height;
    for (int y = 0; y < height; ++y) {
      const auto* row = resized.ptr<std::uint8_t>(y);
      for (int x = 0; x < width; ++x) {
        const std::size_t offset = static_cast<std::size_t>(y + result.pad_y)
                                     * options.input_width
                                 + x + result.pad_x;
        for (int c = 0; c < 3; ++c) {
          result.tensor.values[c * plane + offset] = static_cast<float>(
              row[x * 3 + c] * options.input_scale);
        }
      }
    }
    return result;
  }

  std::vector<ArmorDetection> postprocess(const Tensor& output,
                                          const NetworkInput& input,
                                          const NetworkOptions& options) {
    validateOutputShape(output.shape, options.model);
    if (output.values.size() != elementCount(output.shape)
        || !std::isfinite(input.scale) || input.scale <= 0
        || input.origin_width < 1 || input.origin_height < 1) {
      throw std::invalid_argument(
          "invalid network output buffer or image transform");
    }
    if (options.model == ArmorModel::kRobotPilotsRuneV8) {
      const auto count = static_cast<std::size_t>(output.shape[2]);
      std::vector<ArmorDetection> proposals;
      for (std::size_t i = 0; i < count; ++i) {
        const auto value = [&](int c) {
          return double(output.values[c * count + i]);
        };
        ArmorDetection detection;
        detection.class_id = 0;
        detection.color_id = -1;  // 符模型没有颜色分支，不伪造敌我颜色。
        detection.point_count = 5;
        bool valid = true;
        for (int c = 0; c < 18; ++c) {
          valid = valid && std::isfinite(value(c));
        }
        if (!valid) {
          continue;
        }
        for (int c = 1; c < 3; ++c) {
          if (value(c) > value(detection.class_id)) {
            detection.class_id = c;
          }
        }
        detection.confidence = value(detection.class_id);
        if (detection.confidence < options.confidence_threshold
            || detection.confidence > 1) {
          continue;
        }
        for (int p = 0; p < 5; ++p) {
          const int offset = 3 + 3 * p;
          const double x = (value(offset) - input.pad_x) / input.scale;
          const double y = (value(offset + 1) - input.pad_y) / input.scale;
          valid = valid && value(offset + 2) >= options.keypoint_threshold
               && value(offset + 2) <= 1 && x >= 0 && y >= 0
               && x < input.origin_width && y < input.origin_height;
          detection.points[p] = {x, y};
        }
        if (valid) {
          proposals.push_back(detection);
        }
      }
      std::stable_sort(proposals.begin(), proposals.end(),
                       [](const auto& a, const auto& b) {
                         return a.confidence > b.confidence;
                       });
      const auto center = [](const ArmorDetection& d) {
        std::array<double, 2> result{};
        for (int p : {0, 1, 3, 4}) {
          result[0] += d.points[p][0] / 4;
          result[1] += d.points[p][1] / 4;
        }
        return result;
      };
      std::vector<ArmorDetection> result;
      for (const auto& proposal : proposals) {
        const auto a = center(proposal);
        // 不以共用 R 点做 NMS，否则会把不同扇叶错误合并。
        const bool duplicate = std::any_of(
            result.begin(), result.end(), [&](const auto& kept) {
              const auto b = center(kept);
              return std::hypot(a[0] - b[0], a[1] - b[1])
                   < options.rune_nms_distance_px;
            });
        if (!duplicate) {
          result.push_back(proposal);
        }
        if (result.size() == options.max_detections) {
          break;
        }
      }
      return result;
    }
    const bool v5 = options.model == ArmorModel::kRobotPilotsV5;
    const std::size_t candidates = static_cast<std::size_t>(
        output.shape[v5 ? 1 : 2]);
    const int features = v5 ? 22 : 21;
    std::vector<ArmorDetection> proposals;
    for (std::size_t i = 0; i < candidates; ++i) {
      const auto value = [&](int feature) {
        return static_cast<double>(
            output.values[v5 ? i * 22 + feature : feature * candidates + i]);
      };
      bool valid = true;
      for (int f = 0; f < features; ++f) {
        if (!std::isfinite(value(f))) {
          valid = false;
          break;
        }
      }
      if (!valid) {
        continue;
      }
      ArmorDetection detection;
      const int class_offset = v5 ? 13 : 4;
      const int color_offset = v5 ? 9 : 0;
      detection.class_id = 0;
      detection.color_id = 0;
      for (int c = 1; c < 9; ++c) {
        if (value(class_offset + c)
            > value(class_offset + detection.class_id)) {
          detection.class_id = c;
        }
      }
      for (int c = 1; c < 4; ++c) {
        if (value(color_offset + c)
            > value(color_offset + detection.color_id)) {
          detection.color_id = c;
        }
      }
      // V5 的总体分数为 logit；V8 使用类别分支最大值，不能套用 YOLO 框分数。
      const double logit = v5 ? value(8) : 0;
      detection.confidence = v5 ? (logit >= 0 ? 1.0 / (1.0 + std::exp(-logit))
                                              : std::exp(logit)
                                                    / (1.0 + std::exp(logit)))
                                : value(class_offset + detection.class_id);
      if (detection.confidence < options.confidence_threshold
          || detection.confidence > 1 || detection.color_id == 3
          || (options.target_color >= 0
              && detection.color_id != options.target_color)) {
        continue;
      }
      for (int p = 0; p < 4; ++p) {
        const int offset = (v5 ? 0 : 13) + p * 2;
        const double x = (value(offset) - input.pad_x) / input.scale;
        const double y = (value(offset + 1) - input.pad_y) / input.scale;
        if (x < 0 || x > input.origin_width || y < 0
            || y > input.origin_height) {
          valid = false;
          break;
        }
        detection.points[p] = {x, y};
      }
      const auto box = bounds(detection);
      if (valid && box[2] > box[0] && box[3] > box[1]) {
        proposals.push_back(detection);
      }
    }

    // 跨类别抑制，避免同一装甲板因颜色/数字分类抖动生成多个重叠检测。
    std::stable_sort(proposals.begin(), proposals.end(),
                     [](const auto& a, const auto& b) {
                       return a.confidence > b.confidence;
                     });
    std::vector<ArmorDetection> results;
    for (const auto& proposal : proposals) {
      if (std::none_of(results.begin(), results.end(), [&](const auto& kept) {
            return iou(proposal, kept) > options.nms_threshold;
          })) {
        results.push_back(proposal);
        if (results.size() == options.max_detections) {
          break;
        }
      }
    }
    return results;
  }

  float halfToFloat(std::uint16_t value) noexcept {
    const auto sign = static_cast<std::uint32_t>(value & 0x8000) << 16;
    auto exponent = static_cast<int>((value >> 10) & 0x1f);
    auto mantissa = static_cast<std::uint32_t>(value & 0x3ff);
    std::uint32_t bits = sign;
    if (exponent == 31) {
      bits |= 0x7f800000 | (mantissa << 13);
    } else if (exponent != 0) {
      bits |= static_cast<std::uint32_t>(exponent + 112) << 23
            | (mantissa << 13);
    } else if (mantissa != 0) {
      exponent = -14;
      while ((mantissa & 0x400) == 0) {
        mantissa <<= 1;
        --exponent;
      }
      bits |= static_cast<std::uint32_t>(exponent + 127) << 23
            | ((mantissa & 0x3ff) << 13);
    }
    float result;
    std::memcpy(&result, &bits, sizeof(result));
    return result;
  }

  std::uint16_t floatToHalf(float value) noexcept {
    std::uint32_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    const auto sign = static_cast<std::uint16_t>((bits >> 16) & 0x8000);
    const auto raw_exponent = (bits >> 23) & 0xff;
    const auto mantissa = bits & 0x7fffff;
    if (raw_exponent == 255) {
      return sign | (mantissa ? 0x7e00 : 0x7c00);
    }
    const int exponent = static_cast<int>(raw_exponent) - 127;
    if (exponent > 15) {
      return sign | 0x7c00;
    }
    if (exponent < -25) {
      return sign;
    }
    const bool subnormal = exponent < -14;
    const int shift = subnormal ? -exponent - 1 : 13;
    const auto significand = subnormal ? mantissa | 0x800000 : mantissa;
    auto rounded = significand >> shift;
    const auto remainder = significand & ((1u << shift) - 1);
    const auto midpoint = 1u << (shift - 1);
    if (remainder > midpoint || (remainder == midpoint && (rounded & 1))) {
      ++rounded;
    }
    return sign
         | static_cast<std::uint16_t>((subnormal ? 0 : (exponent + 15) << 10)
                                      + rounded);
  }
}  // namespace pure::autoaim::detector
