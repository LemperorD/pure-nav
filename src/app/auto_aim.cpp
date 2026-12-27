#include <chrono>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

#include "app_common/app_options.hpp"
#include "autoaim_common/detector.hpp"
#include "autoaim_common/runtime/autoaim_backend.hpp"
#include "autoaim_common/runtime/autoaim_config.hpp"
#include "autoaim_common/runtime/parallel_predictors.hpp"
#include "autoaim_common/solver.hpp"
#include "autoaim_common/tracker.hpp"
#include "autoaim_snapshot.hpp"

namespace {
  struct Options {
    std::filesystem::path config_path;
    pure::app::AutoAimConfig config;
    std::string backend_path;
    bool help{false};
    bool check{false};
  };

  Options loadOptions(int argc, char** argv);
  void runAutoAim(const Options& options, pure::core::IDetector& detect,
                  pure::core::ITracker& track, pure::core::IAimSolver& solve,
                  pure::autoaim::ParallelPredictors* parallel,
                  pure::app::AutoAimBackend& backend);
}  // namespace

int main(int argc, char** argv) {
  try {
    const auto options = loadOptions(argc, argv);
    if (options.help) {
      return 0;
    }
    const auto& config = options.config;
    auto detector_factory = pure::autoaim::makeDetectorFactoryFor(
        config.detector_algorithm);
    auto tracker_factory = pure::autoaim::makeTrackerFactoryFor(
        config.predictor_algorithm);
    auto solver_factory = pure::autoaim::makeSolverFactoryFor(
        config.gimbal_algorithm);
    if (options.check) {
      std::cout << "auto aim config valid; detector="
                << config.detector_algorithm
                << " predictor=" << config.predictor_algorithm
                << " gimbal=" << config.gimbal_algorithm
                << " parallel_special_targets="
                << config.parallel_special_targets << '\n';
      return 0;
    }

    pure::app::configureAppLogging("auto_aim");
    PN_LOG_DEBUG("auto_aim", "config=", options.config_path.string(),
                 " detector=", config.detector_algorithm,
                 " predictor=", config.predictor_algorithm,
                 " gimbal=", config.gimbal_algorithm);

    std::unique_ptr<pure::autoaim::ParallelPredictors> parallel;
    if (config.parallel_special_targets) {
      parallel = std::make_unique<pure::autoaim::ParallelPredictors>(
          config.predictor_algorithm, config.rune_detector_algorithm);
      parallel->init();
    }
    auto detector = detector_factory->createTypedProduct();
    auto tracker = tracker_factory->createTypedProduct();
    auto solver = solver_factory->createTypedProduct();
    detector->init();
    tracker->init();
    solver->init();

    const std::string backend_path = options.backend_path.empty()
                                       ? config.backend.string()
                                       : options.backend_path;
    if (backend_path.empty()) {
      throw std::invalid_argument(
          "live auto aim requires backend with camera and gimbal adapter");
    }
    auto backend_handle = pure::app::loadAutoAimBackend(
        backend_path, options.config_path.string());
    if (!backend_handle->publish) {
      throw std::invalid_argument(
          "auto aim backend must provide publish callback");
    }

    auto* detect = dynamic_cast<pure::core::IDetector*>(detector.get());
    auto* track = dynamic_cast<pure::core::ITracker*>(tracker.get());
    auto* solve = dynamic_cast<pure::core::IAimSolver*>(solver.get());
    if (!detect || !track || !solve) {
      throw std::logic_error("factory returned wrong auto aim product");
    }

    pure::app::installStopHandlers();
    PN_LOG_INFO("auto_aim", "started (detector=", config.detector_algorithm,
                ", predictor=", config.predictor_algorithm,
                ", gimbal=", config.gimbal_algorithm, ")");
    runAutoAim(options, *detect, *track, *solve, parallel.get(),
               *backend_handle);
    PN_LOG_INFO("auto_aim", "auto aim stopped");
    return 0;
  } catch (const std::exception& error) {
    PN_LOG_ERROR("auto_aim", error.what());
    return 1;
  }
}

namespace {
  Options loadOptions(int argc, char** argv) {
    const auto args = pure::app::parseAppArguments(
        argc, argv, PURE_NAV_AUTOAIM_CONFIG,
        "pure_nav_auto_aim_process [--config autoaim.yaml] [--backend LIB.so] "
        "[--check-config]",
        {"--backend"});
    Options options;
    options.help = args.help;
    options.check = args.check;
    options.config_path = args.path;
    if (args.help) {
      return options;
    }
    options.config = pure::app::loadAutoAimConfig(args.path.string());
    for (const auto& [flag, value] : args.overrides) {
      if (flag == "--backend") {
        options.backend_path = value;
      }
    }
    return options;
  }

  void runAutoAim(const Options& options, pure::core::IDetector& detect,
                  pure::core::ITracker& track, pure::core::IAimSolver& solve,
                  pure::autoaim::ParallelPredictors* parallel,
                  pure::app::AutoAimBackend& backend) {
    const auto& config = options.config;
    auto last_debug = std::chrono::steady_clock::now()
                    - std::chrono::seconds(1);
    int last_tracking = -1;
    bool last_fire = false;
    while (!pure::app::stopping) {
      pure::core::AutoAimInput input;
      const auto status = backend.next(input);
      if (status == pure::app::AutoAimInputStatus::kFinished) {
        break;
      }
      if (status == pure::app::AutoAimInputStatus::kWaiting) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        continue;
      }
      const auto started = std::chrono::steady_clock::now();
      const auto detections = detect.detect(input.image);
      const auto detected = std::chrono::steady_clock::now();
      auto debug_detections = detections;
      if (parallel) {
        const auto targets = parallel->process(input, detections);
        if (!config.debug_snapshot.empty()) {
          debug_detections.detections.insert(
              debug_detections.detections.end(),
              targets.rune_detections.detections.begin(),
              targets.rune_detections.detections.end());
        }
        if (backend.publish_targets) {
          backend.publish_targets(targets);
        }
      } else {
        track.track(input, detections);
      }
      const auto now_ns =
          std::chrono::duration_cast<std::chrono::nanoseconds>(
              std::chrono::steady_clock::now().time_since_epoch())
              .count();
      const auto request = solve.predictionRequest(now_ns);
      const auto prediction = parallel ? parallel->predict(input.mode, request)
                                       : track.predict(request);
      const auto solution = solve.solve(prediction, input.observer, now_ns);
      backend.publish(solution);

      const int tracking_state = static_cast<int>(prediction.tracking);
      if (tracking_state != last_tracking
          || solution.fire_authorized != last_fire) {
        PN_LOG_INFO("auto_aim", "tracking=", tracking_state,
                    " target_id=", prediction.track_id,
                    " detections=", debug_detections.detections.size(),
                    " fire_authorized=", solution.fire_authorized ? 1 : 0);
        last_tracking = tracking_state;
        last_fire = solution.fire_authorized;
      }

      const auto finished = std::chrono::steady_clock::now();
      if (!config.debug_snapshot.empty()
          && finished - last_debug >= std::chrono::milliseconds(50)) {
        last_debug = finished;
        try {
          pure::ui::writeAutoAimSnapshot(
              config.debug_snapshot, input, debug_detections, prediction,
              solution,
              std::chrono::duration<double, std::milli>(finished - started)
                  .count(),
              std::chrono::duration<double, std::milli>(detected - started)
                  .count());
        } catch (const std::exception& error) {
          PN_LOG_WARN("auto_aim", "debug snapshot: ", error.what());
        }
      }
    }
  }
}  // namespace
