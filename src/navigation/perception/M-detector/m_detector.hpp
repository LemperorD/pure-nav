#pragma once

#include <filesystem>
#include <memory>

#include "factory/navigation_factory.hpp"

namespace pure::perception {
  /**
   * @brief M-detector 球面深度历史、遮挡事件及体素聚类的原生产品。
   * @note 连续观测必须来自同一雷达，姿态为扫描末端雷达位姿。
   *       实例归单一感知线程，失定位或会话变化会清除深度历史。
   */
  class MDetector final : public core::IMotionSegmentation {
  public:
    /// @brief 加载遮挡检测参数，空路径使用仓库 MID360 配置。
    explicit MDetector(const std::filesystem::path& config = {});
    ~MDetector() override;

    /// @brief 清空深度历史并复用已加载的配置。
    void init() override;
    /// @brief 按配准扫描到达事件更新。
    double getFreq() const noexcept override {
      return 0;
    }

    /**
     * @brief 分割运动回波，保留输入坐标、强度和时间。
     * @throws std::invalid_argument 扫描身份、点、姿态或时间顺序不合法。
     * @note 深度历史尚未形成时可以返回完整的空扫描。
     */
    core::PointCloudMap movingPoints(const core::TerrainInput& input) override;

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
  };
}  // namespace pure::perception
