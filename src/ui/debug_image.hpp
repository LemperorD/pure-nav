#pragma once
#include <string>

#include "data/autoaim_ds.hpp"

namespace pure::ui {
  // 保持宽高比、最长边 1280，JPEG 80；无效图像返回空字符串。
  std::string encodeDebugImage(const core::Image& image);
}  // namespace pure::ui
