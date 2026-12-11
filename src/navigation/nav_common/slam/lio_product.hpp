#pragma once
#include "slam/filter.hpp"
#include "slam/scan_index.hpp"

namespace pure::slam {
  class LioSlam : public core::ISlam {
  public:
    ~LioSlam() override;
    LioSlam(LioSlam&&) noexcept;
    LioSlam& operator=(LioSlam&&) noexcept;
    void init() override;
    double getFreq() const noexcept override {
      return 0;
    }
    SlamMode getMode() const noexcept override;
    void setMode(SlamMode mode) override;
    void setPriorMap(const core::PointCloudMap& prior) override;
    core::NavigationState localize(
        const core::LocalizationInput& input) override;
    /// @brief 返回最近一次定位对应的去畸变地图系扫描及雷达位姿。
    std::optional<core::TerrainInput> registeredScan() const override;
    core::PointCloudMap map(const core::LocalizationInput& input) override;

  protected:
    explicit LioSlam(detail::FilterCreator filter_creator,
                     detail::ScanIndexCreator index_creator,
                     detail::UpdatePolicy policy, Config config);

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
  };
}  // namespace pure::slam
