#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace pure::autoaim::detector {

  /// @brief 颜色连通域检测参数。
  struct Options {
    std::array<double, 3> target_rgb{
        {0, 0, 255}
    };               ///< 目标 RGB，0-255。
    double tolerance{80};           ///< 颜色欧氏距离阈值，0-255*sqrt(3)。
    std::size_t min_area{16};       ///< 连通域最小像素数，用于滤除噪点。
    std::size_t max_detections{8};  ///< 最多输出检测数。
  };

  /// @brief 一个连通域的检测结果，坐标单位为像素。
  struct Detection {
    double x{0}, y{0};                ///< 外接框左上角。
    double width{0}, height{0};       ///< 外接框尺寸。
    double center_x{0}, center_y{0};  ///< 面积质心。
    double confidence{0};             ///< 框内前景占比，即紧凑度。
  };

  /// @brief 从 RGB 三通道像素分割颜色连通域。
  /// @param[in] rgb 连续 RGB 像素，每像素 3 字节，行跨度 stride_bytes。
  /// @param[in] width 图像宽，像素；height 图像高，像素。
  /// @param[in] stride_bytes 每行字节数，必须不小于 width*3。
  /// @param[in] options 已校验的检测参数。
  /// @return 按面积降序、面积不低于 min_area 的检测，最多 max_detections 个。
  std::vector<Detection> detect(const std::uint8_t* rgb, std::size_t width,
                                std::size_t height, std::size_t stride_bytes,
                                const Options& options);

}  // namespace pure::autoaim::detector
