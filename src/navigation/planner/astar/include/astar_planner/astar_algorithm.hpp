#pragma once

#include <utility>
#include <vector>

namespace astar_planner {
  /**
   * @brief 在八邻域栅格上搜索最短几何路径，保留每个经过的格元中心。
   * @param[in] costs 行优先代价图，0..252 可通行，253..255 不可通行。
   * @param[in] width 地图宽度，单位为格，必须为正。
   * @param[in] height 地图高度，单位为格，必须为正。
   * @param[in] sx 起点列索引。
   * @param[in] sy 起点行索引。
   * @param[in] gx 终点列索引。
   * @param[in] gy 终点行索引。
   * @param[out] path 栅格坐标路径（索引 + 0.5），包含首尾；失败时清空。
   * @return 输入有效且存在路径时返回 true，否则返回 false。
   * @note 对角步的两个正交邻格必须均可通行。直行代价为 1，对角代价为
   * sqrt(2)，不使用软代价值加权；地图膨胀与连续足迹复核由调用方负责。
   */
  [[nodiscard]] bool generatePath(const std::vector<unsigned char>& costs,
                                  int width, int height, int sx, int sy, int gx,
                                  int gy,
                                  std::vector<std::pair<double, double>>& path);
}  // namespace astar_planner
