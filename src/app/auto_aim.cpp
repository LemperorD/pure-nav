#include <chrono>
#include <csignal>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

#include "autoaim_common/detector.hpp"
#include "autoaim_common/runtime/autoaim_backend.hpp"
#include "autoaim_common/runtime/autoaim_config.hpp"
#include "autoaim_common/runtime/parallel_predictors.hpp"
#include "autoaim_common/solver.hpp"
#include "autoaim_common/tracker.hpp"
#include "log/log.hpp"
#include "autoaim_snapshot.hpp"

namespace {
  volatile std::sig_atomic_t stopping = 0;
  void onSignal(int) {
    stopping = 1;
  }
}  // namespace

int main(int argc, char** argv) {
  try {
    pure::common::log::configureFromEnvironment("auto_aim");
    std::string path = PURE_NAV_AUTOAIM_CONFIG;
    std::string backend_path;
    bool check = false;
    for (int i = 1; i < argc; ++i) {
      const std::string arg(argv[i]);
      if (arg == "--help") {
        std::cout << "Usage: pure_nav_auto_aim_process [--config "
                     "autoaim.yaml] [--backend LIB.so] [--check-config]\n";
        return 0;
      }
      if (arg == "--check-config") {
        check = true;
        continue;
      }
      if ((arg != "--config" && arg != "--backend") || ++i == argc) {
        throw std::invalid_argument("unknown option or missing value: " + arg);
      }
      if (arg == "--config") {
        path = argv[i];
      } else {
        backend_path = argv[i];
      }
    }

    const auto config = pure::app::loadAutoAimConfig(path);

    // 创建工厂即校验算法参数；--check-config 到此即可判定配置有效。
    auto detector_factory = pure::autoaim::makeDetectorFactoryFor(
        config.detector_algorithm);
    auto tracker_factory = pure::autoaim::makeTrackerFactoryFor(
        config.predictor_algorithm);
    auto solver_factory = pure::autoaim::makeSolverFactoryFor(
        config.gimbal_algorithm);
    if (check) {
      std::cout << "auto aim config valid; detector="
                << config.detector_algorithm
                << " predictor=" << config.predictor_algorithm
                << " gimbal=" << config.gimbal_algorithm
                << " parallel_special_targets="
                << config.parallel_special_targets << '\n';
      return 0;
    }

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

    if (backend_path.empty()) {
      backend_path = config.backend.string();
    }
    if (backend_path.empty()) {
      throw std::invalid_argument(
          "live auto aim requires backend with camera and gimbal adapter");
    }
    auto backend_handle = pure::app::loadAutoAimBackend(backend_path, path);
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

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    PN_LOG_INFO("auto_aim", "detector=", config.detector_algorithm,
                " predictor=", config.predictor_algorithm,
                " gimbal=", config.gimbal_algorithm);

    auto last_debug = std::chrono::steady_clock::now() - std::chrono::seconds(1);
    while (!stopping) {
      pure::core::AutoAimInput input;
      const auto status = backend_handle->next(input);
      if (status == pure::app::AutoAimInputStatus::kFinished) {
        break;
      }
      if (status == pure::app::AutoAimInputStatus::kWaiting) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        continue;
      }
      const auto started = std::chrono::steady_clock::now();
      const auto detections = detect->detect(input.image);
      const auto detected = std::chrono::steady_clock::now();
      auto debug_detections = detections;
      if (parallel) {
        const auto targets = parallel->process(input, detections);
        if (!config.debug_snapshot.empty()) {
          debug_detections.detections.insert(debug_detections.detections.end(),
              targets.rune_detections.detections.begin(), targets.rune_detections.detections.end());
        }
        if (backend_handle->publish_targets) {
          backend_handle->publish_targets(targets);
        }
      } else {
        track->track(input, detections);
      }
      const auto now_ns =
          std::chrono::duration_cast<std::chrono::nanoseconds>(
              std::chrono::steady_clock::now().time_since_epoch())
              .count();
      // 检测/滤波结束后再确定控制时刻，预测器将首点与整个 MPC 网格一同对齐。
      const auto request = solve->predictionRequest(now_ns);
      const auto prediction = parallel ? parallel->predict(input.mode, request)
                                       : track->predict(request);
      const auto solution = solve->solve(prediction, input.observer, now_ns);
      backend_handle->publish(solution);
      const auto finished = std::chrono::steady_clock::now();
      if (!config.debug_snapshot.empty() && finished - last_debug >= std::chrono::milliseconds(50)) {
        last_debug = finished;
        try {
          pure::ui::writeAutoAimSnapshot(config.debug_snapshot, input, debug_detections,
              prediction, solution,
              std::chrono::duration<double, std::milli>(finished-started).count(),
              std::chrono::duration<double, std::milli>(detected-started).count());
        } catch (const std::exception& error) {
          PN_LOG_WARN("auto_aim", "debug snapshot: ", error.what());
        }
      }
    }

    PN_LOG_INFO("auto_aim", "auto aim stopped");
    return 0;
  } catch (const std::exception& error) {
    PN_LOG_ERROR("auto_aim", error.what());
    return 1;
  }
}
