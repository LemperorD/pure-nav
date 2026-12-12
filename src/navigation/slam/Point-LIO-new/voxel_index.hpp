#pragma once

#include "slam/scan_index.hpp"

namespace pure::slam::pointlio_new {
  /**
   * @brief 创建独立的增量体素索引。分辨率取自已校验的 index_resolution_m。
   * @note 公共层按地图体素去重并限制总点数。查询限于中心格及 26 邻格，
   *       最多返回五个严格位于搜索半径内的地图系点。
   */
  std::unique_ptr<detail::ScanIndex> makeVoxelIndex(const Config& config);
}  // namespace pure::slam::pointlio_new
