#include "autoaim_common/runtime/parallel_predictors.hpp"

#include <future>
#include <stdexcept>
#include <utility>

#include "autoaim_common/detector.hpp"
#include "autoaim_common/tracker.hpp"

namespace pure::autoaim {
  const core::TargetState& ParallelTargets::selected(
      core::AutoAimMode mode) const {
    const auto index = static_cast<std::size_t>(mode);
    if (index >= targets.size()) {
      throw std::invalid_argument("unknown auto aim mode");
    }
    return targets[index];
  }
  ParallelPredictors::ParallelPredictors(const std::string& vehicle,
                                         const std::string& rune_detector) {
    if (vehicle != "vehicle_ekf" && vehicle != "constant_velocity") {
      throw std::invalid_argument(
          "parallel vehicle predictor must be a vehicle algorithm");
    }
    if (rune_detector != "rune_onnxruntime" && rune_detector != "rune_openvino"
        && rune_detector != "rune_cuda") {
      throw std::invalid_argument(
          "parallel rune detector must use five-keypoint model");
    }
    const std::array<std::string, 4> names{vehicle, "outpost", "rune_small",
                                           "rune_large"};
    for (std::size_t i = 0; i < names.size(); ++i) {
      trackers_[i] = makeTrackerFactoryFor(names[i])->createTypedProduct();
    }
    rune_detector_ =
        makeDetectorFactoryFor(rune_detector)->createTypedProduct();
  }
  ParallelPredictors::ParallelPredictors(
      std::array<std::unique_ptr<core::IAutoAimProduct>, 4> trackers,
      std::unique_ptr<core::IAutoAimProduct> rune_detector)
      : trackers_(std::move(trackers)),
        rune_detector_(std::move(rune_detector)) {
    for (const auto& tracker : trackers_) {
      if (!dynamic_cast<core::ITracker*>(tracker.get())) {
        throw std::invalid_argument("parallel predictor received non-tracker");
      }
    }
    if (!dynamic_cast<core::IDetector*>(rune_detector_.get())) {
      throw std::invalid_argument("parallel predictor received non-detector");
    }
  }
  void ParallelPredictors::init() {
    initialized_ = false;
    rune_detector_->init();
    for (auto& tracker : trackers_) {
      tracker->init();
    }
    initialized_ = true;
  }
  core::TargetPrediction ParallelPredictors::predict(
      core::AutoAimMode mode,
      const core::TargetPredictionRequest& request) const {
    const auto index = static_cast<std::size_t>(mode);
    if (!initialized_ || index >= trackers_.size()) {
      throw std::invalid_argument(
          "parallel predictor not initialized or invalid mode");
    }
    auto result =
        dynamic_cast<const core::ITracker&>(*trackers_[index]).predict(request);
    if (result.track_id >= (std::uint64_t{1} << 62)) {
      throw std::overflow_error("parallel target track id exhausted");
    }
    if (result.track_id != 0) {
      result.track_id |= std::uint64_t(index) << 62;
    }
    return result;
  }
  ParallelTargets ParallelPredictors::process(
      const core::AutoAimInput& input, const core::DetectionFrame& armor) {
    if (!initialized_) {
      throw std::logic_error("parallel predictors not initialized");
    }
    // 每帧的异步任务持有当前快照的只读引用。future 析构也会 join，
    // 因而异常路径不会留下访问已释放图像/产品的后台任务。
    auto rune_detection = std::async(std::launch::async, [&] {
      return dynamic_cast<core::IDetector&>(*rune_detector_)
          .detect(input.image);
    });
    auto vehicle = std::async(std::launch::async, [&] {
      return dynamic_cast<core::ITracker&>(*trackers_[0]).track(input, armor);
    });
    auto outpost = std::async(std::launch::async, [&] {
      return dynamic_cast<core::ITracker&>(*trackers_[1]).track(input, armor);
    });
    ParallelTargets result;
    result.rune_detections = rune_detection.get();
    auto small = std::async(std::launch::async, [&] {
      return dynamic_cast<core::ITracker&>(*trackers_[2])
          .track(input, result.rune_detections);
    });
    result.targets[3] = dynamic_cast<core::ITracker&>(*trackers_[3])
                            .track(input, result.rune_detections);
    result.targets[2] = small.get();
    result.targets[0] = vehicle.get();
    result.targets[1] = outpost.get();
    // 各实例的内部轨迹编号独立；高两位标记模式，防止切模式后同号异物。
    for (std::size_t i = 0; i < result.targets.size(); ++i) {
      auto& id = result.targets[i].track_id;
      if (id >= (std::uint64_t{1} << 62)) {
        throw std::overflow_error("parallel target track id exhausted");
      }
      if (id != 0) {
        id |= std::uint64_t(i) << 62;
      }
    }
    return result;
  }
}  // namespace pure::autoaim
