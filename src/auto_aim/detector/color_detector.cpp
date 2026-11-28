#include "color_detector.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace pure::autoaim::detector {

  std::vector<Detection> detect(const std::uint8_t* rgb, std::size_t width,
                                std::size_t height, std::size_t stride_bytes,
                                const Options& options) {
    std::vector<Detection> result;
    if (rgb == nullptr || width == 0 || height == 0
        || stride_bytes < width * 3) {
      return result;
    }

    // 前景掩码：颜色距离不超过阈值即视为目标候选。
    const std::size_t total = width * height;
    std::vector<std::uint8_t> foreground(total, 0);
    const auto& target = options.target_rgb;
    const double tolerance = options.tolerance;
    for (std::size_t y = 0; y < height; ++y) {
      const std::uint8_t* row = rgb + y * stride_bytes;
      for (std::size_t x = 0; x < width; ++x) {
        const double dr = row[x * 3] - target[0];
        const double dg = row[x * 3 + 1] - target[1];
        const double db = row[x * 3 + 2] - target[2];
        if (std::sqrt(dr * dr + dg * dg + db * db) <= tolerance) {
          foreground[y * width + x] = 1;
        }
      }
    }

    // 四邻域连通域标记，统计外接框、面积与质心。
    struct Blob {
      std::size_t min_x = std::numeric_limits<std::size_t>::max();
      std::size_t max_x = 0;
      std::size_t min_y = std::numeric_limits<std::size_t>::max();
      std::size_t max_y = 0;
      std::size_t area = 0;
      double sum_x = 0, sum_y = 0;
    };
    std::vector<Blob> blobs;
    std::vector<std::uint8_t> visited(total, 0);
    std::vector<std::size_t> queue;
    for (std::size_t start = 0; start < total; ++start) {
      if (!foreground[start] || visited[start]) {
        continue;
      }
      Blob blob;
      queue.clear();
      queue.push_back(start);
      visited[start] = 1;
      for (std::size_t head = 0; head < queue.size(); ++head) {
        const std::size_t index = queue[head];
        const std::size_t x = index % width, y = index / width;
        blob.min_x = std::min(blob.min_x, x);
        blob.max_x = std::max(blob.max_x, x);
        blob.min_y = std::min(blob.min_y, y);
        blob.max_y = std::max(blob.max_y, y);
        ++blob.area;
        blob.sum_x += static_cast<double>(x);
        blob.sum_y += static_cast<double>(y);
        if (x > 0 && foreground[index - 1] && !visited[index - 1]) {
          visited[index - 1] = 1;
          queue.push_back(index - 1);
        }
        if (x + 1 < width && foreground[index + 1] && !visited[index + 1]) {
          visited[index + 1] = 1;
          queue.push_back(index + 1);
        }
        if (y > 0 && foreground[index - width] && !visited[index - width]) {
          visited[index - width] = 1;
          queue.push_back(index - width);
        }
        if (y + 1 < height && foreground[index + width]
            && !visited[index + width]) {
          visited[index + width] = 1;
          queue.push_back(index + width);
        }
      }
      blobs.push_back(blob);
    }

    std::sort(blobs.begin(), blobs.end(),
              [](const Blob& a, const Blob& b) { return a.area > b.area; });
    for (const auto& blob : blobs) {
      if (blob.area < options.min_area) {
        continue;
      }
      if (result.size() >= options.max_detections) {
        break;
      }
      Detection detection;
      detection.x = static_cast<double>(blob.min_x);
      detection.y = static_cast<double>(blob.min_y);
      detection.width = static_cast<double>(blob.max_x - blob.min_x + 1);
      detection.height = static_cast<double>(blob.max_y - blob.min_y + 1);
      detection.center_x = blob.sum_x / blob.area;
      detection.center_y = blob.sum_y / blob.area;
      detection.confidence = static_cast<double>(blob.area)
                           / (detection.width * detection.height);
      result.push_back(detection);
    }
    return result;
  }

}  // namespace pure::autoaim::detector
