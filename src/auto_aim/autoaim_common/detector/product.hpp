#pragma once

#include <array>
#include <cstddef>

#include "factory/autoaim_factory.hpp"

namespace pure::autoaim::detail {

  /** @brief 颜色阈值检测产品，包装 detector 目录的颜色连通域内核。 */
  class ColorDetector final : public core::IDetector {
  public:
    /** @brief 工厂已校验的产品参数快照。 */
    struct Options {
      std::array<double, 3> target_rgb{0, 0, 255};  ///< 目标 RGB。
      double tolerance{80};                         ///< 颜色距离阈值。
      std::size_t min_area{16};                     ///< 最小连通域面积。
      std::size_t max_detections{8};                ///< 单帧最多检测数。
      double frequency_hz{30};                      ///< 建议调度频率。
    };

    /** @brief 使用已校验的参数构造产品。 */
    explicit ColorDetector(Options options);

    /** @brief 初始化检测产品；本产品无跨帧状态。 */
    void init() override;

    /** @brief 返回建议调度频率，单位 Hz。 */
    double getFreq() const noexcept override;

    /** @brief 检测单帧图像；像素布局无效时返回无效检测帧。 */
    core::DetectionFrame detect(const core::Image& image) override;

  private:
    Options options_;
  };

}  // namespace pure::autoaim::detail
