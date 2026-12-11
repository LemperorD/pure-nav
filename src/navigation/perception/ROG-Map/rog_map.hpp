#pragma once

#include <filesystem>
#include <memory>

#include "factory/navigation_factory.hpp"

namespace pure::perception {
  /**
   * @brief ROG-Map 原生适配；输入已去畸变、配准到 Map/Odom 的同帧扫描。
   * @note 单实例由感知线程独占；输出快照独立于内核，允许跨线程只读共享。
   *       占据证据不代表地面支撑或可通行性。
   */
  class RogMap final : public core::IOccupancyMap {
  public:
    /** @brief 加载模块默认配置；非空路径用于离线测试和独立工具。 */
    explicit RogMap(const std::filesystem::path& config = {});
    ~RogMap() override;
    RogMap(const RogMap&) = delete;
    RogMap& operator=(const RogMap&) = delete;

    /// @brief 清除占据和 ESDF 历史，保留已加载的配置。
    void init() override;
    /// @brief 由同帧雷达观测触发更新。
    double getFreq() const noexcept override {
      return 0;
    }

    /**
     * @brief 融合一次完整观测，返回原始概率分类的三维网格快照。
     * @throws std::invalid_argument 输入无效、重复或乱序；新定位会话自动清图。
     * @note 失定位观测不融合并重置历史，返回空指针。
     */
    std::shared_ptr<const core::GridMap3D> update(
        const core::TerrainInput& input) override;

    /** @brief 当前已更新区域的水平 ESDF 切片，单位 m，距离存于 intensity。
     * @param z 参考系高度，m；未知体素不输出；未启用 ESDF 时返回空帧。
     * @note 由融合线程调用，输出独立于内核，最多约 20000 点。
     */
    core::PointCloudMap distanceSlice(double z) const override;

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
  };
}  // namespace pure::perception
