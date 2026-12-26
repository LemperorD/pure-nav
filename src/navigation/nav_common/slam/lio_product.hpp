#pragma once
#include "slam/filter.hpp"
#include "slam/scan_index.hpp"

namespace pure::slam {
  /// @brief 最近一次 LIO 扫描点面配准的统计结果。
  struct PointPlaneMatchStats {
    bool matched{false};            ///< 是否达到最小匹配点数。
    std::size_t total_points{0};    ///< 本帧输入点数。
    std::size_t matched_points{0};  ///< 参与平面约束的点数。
    double residual_rms_m{0.0};     ///< 点面残差 RMS，m。
    double residual_p95_m{0.0};     ///< 点面残差绝对值 P95，m。
  };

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
    /// @brief 返回最近一次定位扫描的点面配准统计。
    PointPlaneMatchStats lastMatchStats() const;

  protected:
    explicit LioSlam(detail::FilterCreator filter_creator,
                     detail::ScanIndexCreator index_creator,
                     detail::UpdatePolicy policy, Config config);

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
  };
}  // namespace pure::slam
