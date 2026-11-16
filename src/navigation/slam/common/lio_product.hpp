#pragma once
#include "common/filter.hpp"

namespace pure::slam {
class LioSlam : public core::ISlam {
public:
  ~LioSlam() override;
  LioSlam(LioSlam&&) noexcept;
  LioSlam& operator=(LioSlam&&) noexcept;
  void init() override;
  double getFreq() const noexcept override { return 0; }
  SlamMode getMode() const noexcept override;
  void setMode(SlamMode mode) override;
  void setPriorMap(const core::PointCloudMap& prior) override;
  core::NavigationState localize(const core::LocalizationInput& input) override;
  core::PointCloudMap map(const core::LocalizationInput& input) override;
protected:
  explicit LioSlam(detail::FilterCreator filter_creator, detail::UpdatePolicy policy, Config config);
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
