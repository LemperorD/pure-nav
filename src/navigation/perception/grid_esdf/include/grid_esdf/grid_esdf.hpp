#pragma once

#include <vector>

namespace pure::perception {
  /**
   * @brief 根据二维栅格构造带符号的欧氏距离场。
   * @param[in] costs 按行存储的代价栅格，包含 width × height 个格子。
   * @param[in] width 栅格列数，必须为正。
   * @param[in] height 栅格行数，必须为正。
   * @param[in] resolution 格子边长（m），必须为正且有限。
   * @param[in] blocked_at 大于或等于此代价的格子视为障碍。
   * @return 到另一类别格子中心的距离（m），可通行格为正，障碍格为负。
   * @throws std::invalid_argument 栅格尺寸与数据长度不符时。
   */
  std::vector<float> signedDistance2D(const std::vector<unsigned char>& costs,
                                      int width, int height, double resolution,
                                      unsigned char blocked_at);
}  // namespace pure::perception
