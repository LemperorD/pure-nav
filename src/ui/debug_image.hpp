#pragma once
#include <string>

#include "data/autoaim_ds.hpp"

namespace pure::ui {
  /** @brief 将输入图像按比例缩至最长边 1280 并编码为质量 80 的 JPEG data URL。
   * @param image RGB8/BGR8/Mono8 图像，可含行填充，原像素不修改。
   * @return 完整 data URL；尺寸、步长或缓冲无效时返回空字符串。
   */
  std::string encodeDebugImage(const core::Image& image);
}  // namespace pure::ui
