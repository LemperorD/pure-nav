#include "vision_pipeline.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "autoaim_common/detector.hpp"
#include "autoaim_common/runtime/parallel_predictors.hpp"
#include "autoaim_common/tracker.hpp"

namespace pure::simulation {
  namespace {
    core::AutoAimMode modeValue(const std::string& mode) {
      if (mode == "vehicle") {
        return core::AutoAimMode::kVehicle;
      }
      if (mode == "outpost") {
        return core::AutoAimMode::kOutpost;
      }
      if (mode == "rune_small") {
        return core::AutoAimMode::kSmallRune;
      }
      if (mode == "rune_large") {
        return core::AutoAimMode::kLargeRune;
      }
      throw std::invalid_argument("unknown vision mode: " + mode);
    }
    bool isRune(core::AutoAimMode mode) {
      return mode == core::AutoAimMode::kSmallRune
          || mode == core::AutoAimMode::kLargeRune;
    }
    const char* detectorAlgorithm(const std::string& detector) {
      if (detector == "armor_network" || detector == "onnxruntime") {
        return "onnxruntime";
      }
      if (detector == "color_detector") {
        return "color_detector";
      }
      throw std::invalid_argument("unsupported vision detector: " + detector);
    }
  }  // namespace

  core::AutoAimMode parseVisionMode(const std::string& mode) {
    return modeValue(mode);
  }

  VisionOptions validateVisionOptions(VisionOptions options) {
    if (options.source != "rendered" && options.source != "synthetic") {
      throw std::invalid_argument(
          "vision source must be rendered or synthetic");
    }
    if (options.detector != "armor_network"
        && options.detector != "color_detector"
        && options.detector != "onnxruntime") {
      throw std::invalid_argument(
          "vision detector must be armor_network or color_detector");
    }
    modeValue(options.mode);
    if (options.enemy_team != "red" && options.enemy_team != "blue") {
      throw std::invalid_argument("vision enemy_team must be red or blue");
    }
    if (!std::isfinite(options.max_frame_age_ms)
        || options.max_frame_age_ms <= 0.0
        || options.max_frame_age_ms > 5000.0) {
      throw std::invalid_argument("invalid max_frame_age_ms");
    }
    if (!std::isfinite(options.startup_timeout_s)
        || options.startup_timeout_s <= 0.0
        || options.startup_timeout_s > 3600.0) {
      throw std::invalid_argument("invalid startup_timeout_s");
    }
    if (options.allow_synthetic_fallback) {
      throw std::invalid_argument("rendered vision forbids synthetic fallback");
    }
    return options;
  }

  struct VisionPipeline::Impl {
    VisionOptions options;
    bool initialized{false};
    std::unique_ptr<core::IAutoAimProduct> detector;
    std::unique_ptr<core::IAutoAimProduct> single_tracker;
    std::unique_ptr<autoaim::ParallelPredictors> predictors;
    core::AutoAimMode mode{core::AutoAimMode::kVehicle};

    explicit Impl(VisionOptions input)
        : options(validateVisionOptions(std::move(input))),
          mode(modeValue(options.mode)) {
    }

    void init() {
      initialized = false;
      detector.reset();
      single_tracker.reset();
      predictors.reset();
      mode = modeValue(options.mode);
      const bool rune = isRune(mode);
      if (!rune) {
        detector = autoaim::makeDetectorFactoryFor(
                       detectorAlgorithm(options.detector))
                       ->createTypedProduct();
        detector->init();
        // 车辆/前哨站模式仅初始化对应跟踪器，避免每帧额外空跑能量机关 ONNX
        // 大模型。
        const std::string tracker_name = mode == core::AutoAimMode::kOutpost
                                           ? "outpost"
                                           : options.vehicle_tracker;
        single_tracker =
            autoaim::makeTrackerFactoryFor(tracker_name)->createTypedProduct();
        single_tracker->init();
      } else {
        predictors = std::make_unique<autoaim::ParallelPredictors>(
            options.vehicle_tracker, options.rune_detector);
        predictors->init();
      }
      initialized = true;
    }

    VisionResult process(const core::AutoAimInput& input,
                         core::Timestamp control_stamp_ns) {
      if (!initialized || (!single_tracker && !predictors)) {
        throw std::logic_error("vision pipeline is not initialized");
      }
      VisionResult result;
      core::DetectionFrame armor;
      armor.header = input.image.header;
      armor.status = core::DataStatus::kValid;
      if (!isRune(mode) && detector) {
        auto* detect = dynamic_cast<core::IDetector*>(detector.get());
        if (!detect) {
          throw std::logic_error("vision detector product type mismatch");
        }
        armor = detect->detect(input.image);
        result.detections_valid = armor.status == core::DataStatus::kValid;
        if (!result.detections_valid) {
          result.last_error = "armor detector failed";
          armor.detections.clear();
          armor.status = core::DataStatus::kValid;
        } else if (options.detector != "color_detector") {
          const int wanted = options.enemy_team == "red" ? 1 : 0;
          auto& items = armor.detections;
          items.erase(
              std::remove_if(items.begin(), items.end(),
                             [&](const core::DetectResult& d) {
                               if (d.color_id != wanted) {
                                 return true;
                               }
                               if (mode == core::AutoAimMode::kOutpost) {
                                 return d.class_id != 6;
                               }
                               return d.class_id >= 6;
                             }),
              items.end());
        }
        auto* tracker = dynamic_cast<core::ITracker*>(single_tracker.get());
        if (!tracker) {
          throw std::logic_error("vision tracker product type mismatch");
        }
        result.detections = armor;
        result.target = tracker->track(input, armor);
        const core::TargetPredictionRequest request{control_stamp_ns, 10000000,
                                                    1};
        result.prediction = tracker->predict(request);
        return result;
      }

      // 能量机关模式走 ParallelPredictors 内的独立五关键点符模型。
      armor.detections.clear();
      const auto targets = predictors->process(input, armor);
      result.detections = targets.rune_detections;
      result.rune_detections = targets.rune_detections;
      result.rune_valid = targets.rune_detections.status
                       == core::DataStatus::kValid;
      if (!result.rune_valid && result.last_error.empty()) {
        result.last_error = "rune detector failed";
      }
      const auto selected = static_cast<std::size_t>(mode);
      result.target = targets.targets[selected];
      const core::TargetPredictionRequest request{control_stamp_ns, 10000000,
                                                  1};
      result.prediction = predictors->predict(mode, request);
      return result;
    }

    void reset() {
      if (initialized) {
        init();
      }
    }
  };

  VisionPipeline::VisionPipeline()
      : impl_(std::make_unique<Impl>(VisionOptions{})) {
  }
  VisionPipeline::VisionPipeline(VisionOptions options)
      : impl_(std::make_unique<Impl>(std::move(options))) {
  }
  VisionPipeline::~VisionPipeline() = default;
  void VisionPipeline::init() {
    impl_->init();
  }
  void VisionPipeline::init(const VisionOptions& options) {
    impl_->options = validateVisionOptions(options);
    impl_->init();
  }
  VisionResult VisionPipeline::process(const core::AutoAimInput& input,
                                       core::Timestamp control_stamp_ns) {
    return impl_->process(input, control_stamp_ns);
  }
  void VisionPipeline::reset() {
    impl_->reset();
  }
  const VisionOptions& VisionPipeline::options() const noexcept {
    return impl_->options;
  }
}  // namespace pure::simulation
