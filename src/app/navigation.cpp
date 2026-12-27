#include <atomic>
#include <chrono>
#include <future>
#include <iostream>
#include <memory>
#include <thread>
#include <vector>

#include "app_common/app_options.hpp"
#include "app_common/bounded_queue.hpp"
#include "app_common/periodic_worker.hpp"
#include "app_common/worker_group.hpp"
#include "debug_snapshot.hpp"
#include "nav_common/controller.hpp"
#include "nav_common/planner.hpp"
#include "nav_common/runtime/navigation_recorder.hpp"
#include "nav_common/runtime/navigation_runtime.hpp"
#include "nav_common/slam.hpp"

namespace {
  struct Options {
    std::filesystem::path config_path;
    pure::app::NavigationConfig config;
    std::string backend_path;
    bool help{false};
    bool check{false};
  };

  Options loadOptions(int argc, char** argv);
  std::vector<pure::ui::DebugEvent> recentDebugEvents();
  template <class T>
  std::unique_ptr<T> createModule(
      const pure::core::INavigationFactory& factory);
  void runAutonomous(pure::app::NavigationRuntime& runtime,
                     const pure::app::NavigationConfig& config,
                     pure::app::NavigationBackend& backend,
                     pure::app::ReadChassisMotion read_chassis_motion);
  void runLiveMapping(pure::app::NavigationRuntime& runtime,
                      pure::app::NavigationBackend& backend);
}  // namespace

int main(int argc, char** argv) {
  try {
    const auto options = loadOptions(argc, argv);
    if (options.help) {
      return 0;
    }
    const auto& config = options.config;
    auto factory = pure::slam::makeFactoryFor(
        config.slam_algorithm,
        config.mapping ? pure::core::ISlam::SlamMode::kMapping
                       : pure::core::ISlam::SlamMode::kLocalization,
        config.prior_map);
    std::unique_ptr<pure::core::INavigationFactory> planner;
    std::unique_ptr<pure::core::INavigationFactory> controller_factory;
    if (config.autonomous) {
      planner = pure::planner::makeFactoryFor(config.planner_algorithm);
      controller_factory = pure::controller::makeFactoryFor(
          config.controller_algorithm);
    }
    if (options.check) {
      if (config.use_livox) {
        auto input = pure::app::makeLivoxInput(config.livox);
      }
      if (!config.prior_map.empty()) {
        pure::app::readMap(config.prior_map);
      }
      for (const auto& scan : config.scans) {
        pure::app::readScan(scan);
      }
      std::cout << "navigation config valid; workers="
                << (config.autonomous ? 8 : 1) << '\n';
      return 0;
    }

    pure::app::configureAppLogging("navigation");
    PN_LOG_DEBUG("navigation", "config=", options.config_path.string(),
                 " slam=", config.slam_algorithm, " slam_params=",
                 pure::slam::defaultConfigPath(config.slam_algorithm).string(),
                 " planner=", config.planner_algorithm,
                 " controller=", config.controller_algorithm);

    const std::string backend_path = options.backend_path.empty()
                                       ? config.backend.string()
                                       : options.backend_path;
    pure::app::NavigationBackendHandle backend;
    pure::app::ReadChassisMotion read_chassis_motion = nullptr;
    if (!backend_path.empty()) {
      if (config.use_livox) {
        throw std::invalid_argument("choose built-in Livox input or --backend");
      }
      backend = pure::app::loadNavigationBackend(
          backend_path, options.config_path.string(), &read_chassis_motion);
    } else if (config.use_livox) {
      backend = pure::app::makeLivoxInput(config.livox);
    }
    if ((config.autonomous || config.scans.empty()) && !backend) {
      throw std::invalid_argument(
          "live input/autonomous operation requires backend in navigation YAML "
          "with calibrated sensor adapter and navigation products; use scans "
          "for remote mapping replay");
    }
    if (backend && !config.scans.empty()) {
      throw std::invalid_argument(
          "choose backend live input or configured scan replay");
    }
    if (config.autonomous && !backend->publish) {
      throw std::invalid_argument(
          "autonomous backend must provide output callback");
    }

    auto modules = backend ? std::move(backend->modules)
                           : pure::app::AutonomousModules{};
    if (config.autonomous) {
      modules.planner = createModule<pure::core::IPlan>(*planner);
      modules.local_planner = createModule<pure::core::IPlan>(*planner);
      modules.controller = createModule<pure::core::IControl>(
          *controller_factory);
    }

    pure::app::NavigationRuntime runtime(config, *factory, std::move(modules));
    pure::app::installStopHandlers();

    std::unique_ptr<pure::app::NavigationRecorder> recorder;
    if (!config.recording.directory.empty()) {
      recorder = std::make_unique<pure::app::NavigationRecorder>(
          config.recording);
      PN_LOG_INFO("recording", "enabled -> ",
                  config.recording.directory.string());
    }
    if (backend && recorder) {
      auto original_next = backend->next;
      auto original_publish = backend->publish;
      auto* target = recorder.get();
      auto warned = std::make_shared<std::atomic<bool>>(false);
      backend->next = [original_next, target,
                       warned](pure::core::LocalizationInput& input) {
        const auto status = original_next(input);
        if (status == pure::app::NavigationInputStatus::kScan) {
          try {
            target->recordInput(input);
          } catch (const std::exception& error) {
            if (!warned->exchange(true)) {
              PN_LOG_WARN("recording", "input record failed: ", error.what());
            }
          }
        }
        return status;
      };
      if (original_publish) {
        backend->publish = [original_publish, target,
                            warned](const pure::core::ChassisCommand& command) {
          try {
            target->recordCommand(command);
          } catch (const std::exception& error) {
            if (!warned->exchange(true)) {
              PN_LOG_WARN("recording", "command record failed: ", error.what());
            }
          }
          original_publish(command);
        };
      }
    }

    bool debug_failed = false;
    auto publish_debug = [&] {
      if (config.debug_snapshot.empty() && !recorder) {
        return;
      }
      try {
        auto snapshot = runtime.debugSnapshot();
        if (recorder) {
          recorder->recordSnapshot(snapshot);
        }
        if (!config.debug_snapshot.empty()) {
          pure::ui::SnapshotExtras extras;
          extras.occupancy = snapshot.occupancy;
          extras.goal = snapshot.goal;
          extras.accepts_goals = snapshot.accepts_goals;
          extras.goal_status = snapshot.goal_status;
          extras.surface = snapshot.surface;
          extras.esdf = snapshot.esdf;
          extras.scan = std::move(snapshot.scan);
          extras.dynamic_obstacles = std::move(snapshot.dynamic_obstacles);
          extras.m_detector_points = std::move(snapshot.m_detector_points);
          extras.dynamic_source = std::move(snapshot.dynamic_source);
          extras.events = recentDebugEvents();
          pure::ui::writeDebugSnapshot(config.debug_snapshot, snapshot.state,
                                       snapshot.map, snapshot.global_route,
                                       snapshot.trajectory, extras);
        }
        debug_failed = false;
      } catch (const std::exception& error) {
        if (!debug_failed) {
          PN_LOG_WARN("navigation", "debug snapshot: ", error.what());
        }
        debug_failed = true;
      }
    };

    pure::app::WorkerGroup debug_workers;
    if (!config.debug_snapshot.empty() || recorder) {
      debug_workers.launch([&] {
        pure::app::runPeriodic(20, debug_workers.stopFlag(),
                               [&](auto, double) { publish_debug(); });
      });
    }

    std::exception_ptr input_error;
    try {
      PN_LOG_INFO("navigation", "started (mode=",
                  config.autonomous ? "autonomous" : "mapping",
                  ", slam=", config.slam_algorithm,
                  ", workers=", runtime.workerCount(), ")");
      if (config.autonomous) {
        runAutonomous(runtime, config, *backend, read_chassis_motion);
      } else if (backend) {
        runLiveMapping(runtime, *backend);
      } else {
        for (const auto& file : config.scans) {
          if (pure::app::stopping) {
            break;
          }
          runtime.process(pure::app::readScan(file));
        }
      }
    } catch (...) {
      input_error = std::current_exception();
    }

    debug_workers.requestStop();
    debug_workers.joinAll();
    publish_debug();
    if (recorder) {
      recorder->close();
      const auto status = recorder->status();
      PN_LOG_INFO("recording", "closed (files=", status.files,
                  ", packets=", status.packets, ", dropped=", status.dropped,
                  status.error.empty() ? ")" : ", error=" + status.error + ")");
    }
    if (config.mapping) {
      if (runtime.debugSnapshot().map.points.size() >= 5) {
        runtime.saveMap();
        PN_LOG_INFO("slam", "saved map -> ", config.output_map.string());
      } else {
        PN_LOG_WARN("slam", "no usable map yet; output map was not written");
      }
    }
    if (input_error) {
      std::rethrow_exception(input_error);
    }
    PN_LOG_INFO("navigation", "navigation stopped cleanly");
    return 0;
  } catch (const std::exception& error) {
    PN_LOG_ERROR("navigation", "navigation process: ", error.what());
    return 1;
  }
}

namespace {
  Options loadOptions(int argc, char** argv) {
    const auto args = pure::app::parseAppArguments(
        argc, argv, PURE_NAV_NAVIGATION_CONFIG,
        "pure_nav_navigation_process [--config navigation.yaml] "
        "[--backend LIB.so] [--check-config]",
        {"--backend"});
    Options options;
    options.help = args.help;
    options.check = args.check;
    options.config_path = args.path;
    if (args.help) {
      return options;
    }
    options.config = pure::app::loadNavigationConfig(args.path);
    for (const auto& [flag, value] : args.overrides) {
      if (flag == "--backend") {
        options.backend_path = value;
      }
    }
    return options;
  }

  std::vector<pure::ui::DebugEvent> recentDebugEvents() {
    const auto records = pure::common::log::recentRecords(
        48, pure::common::log::Level::kInfo);
    std::vector<pure::ui::DebugEvent> events;
    events.reserve(records.size());
    for (const auto& r : records) {
      const char* lvl = "INFO";
      if (r.level == pure::common::log::Level::kWarn) {
        lvl = "WARN";
      } else if (r.level == pure::common::log::Level::kError) {
        lvl = "ERROR";
      } else if (r.level == pure::common::log::Level::kDebug) {
        lvl = "DEBUG";
      }
      events.push_back({r.timestamp_ms, lvl, r.component, r.message});
    }
    return events;
  }

  template <class T>
  std::unique_ptr<T> createModule(
      const pure::core::INavigationFactory& factory) {
    auto product = factory.createTypedProduct();
    auto* typed = dynamic_cast<T*>(product.get());
    if (!typed) {
      throw std::logic_error("factory returned wrong navigation product");
    }
    product.release();
    return std::unique_ptr<T>(typed);
  }

  struct PendingFrame {
    explicit PendingFrame(pure::core::LocalizationInput scan)
        : input(std::move(scan)) {
    }

    const pure::core::LocalizationInput input;
    std::promise<pure::core::NavigationState> state;
    std::promise<pure::core::LocalizationInput> prepared;
  };

  void runAutonomous(pure::app::NavigationRuntime& runtime,
                     const pure::app::NavigationConfig& config,
                     pure::app::NavigationBackend& backend,
                     pure::app::ReadChassisMotion read_chassis_motion) {
    using namespace pure::app;
    using Frame = std::shared_ptr<PendingFrame>;

    const auto signal_requested = [] { return stopping != 0; };
    constexpr std::size_t kInputQueueCapacity = 2;
    BoundedQueue<Frame> slam_queue(kInputQueueCapacity);
    BoundedQueue<Frame> preprocess_queue(kInputQueueCapacity);
    BoundedQueue<Frame> terrain_queue(kInputQueueCapacity);
    WorkerGroup workers;
    const auto& stop = workers.stopFlag();
    std::vector<std::size_t> input_workers;

    try {
      input_workers.push_back(workers.launch([&] {
        Frame frame;
        while (slam_queue.pop(frame, stop)) {
          frame->state.set_value(runtime.localize(frame->input));
        }
      }));

      input_workers.push_back(workers.launch([&] {
        Frame frame;
        while (preprocess_queue.pop(frame, stop)) {
          frame->prepared.set_value(runtime.preprocess(frame->input));
        }
      }));

      input_workers.push_back(workers.launch([&] {
        Frame frame;
        while (terrain_queue.pop(frame, stop)) {
          auto state = frame->state.get_future();
          auto prepared = frame->prepared.get_future();
          while (!stop
                 && state.wait_for(std::chrono::milliseconds(10))
                        != std::future_status::ready) {
          }
          while (!stop
                 && prepared.wait_for(std::chrono::milliseconds(10))
                        != std::future_status::ready) {
          }
          if (stop) {
            break;
          }
          runtime.perceive(prepared.get(), state.get());
        }
      }));

      workers.launch([&] {
        runPeriodic(config.decision_hz, stop,
                    [&](auto, double) { runtime.decide(); });
      });

      workers.launch([&] {
        runPeriodic(config.global_planning_hz, stop,
                    [&](auto, double) { runtime.planGlobal(); });
      });

      workers.launch([&] {
        runPeriodic(config.local_planning_hz, stop,
                    [&](auto, double) { runtime.planLocal(); });
      });

      workers.launch([&] {
        runPeriodic(runtime.controllerFrequency(), stop,
                    [&](auto now, double dt) {
                      const auto now_ns =
                          std::chrono::duration_cast<std::chrono::nanoseconds>(
                              now.time_since_epoch())
                              .count();
                      pure::core::ChassisMotion motion;
                      if (read_chassis_motion
                          && read_chassis_motion(&backend, &motion)) {
                        runtime.setChassisMotion(motion);
                      }
                      backend.publish(runtime.control(now_ns, dt));
                    });
      });

      while (!stop && !signal_requested()) {
        pure::core::LocalizationInput input;
        const auto status = backend.next(input);
        if (status == NavigationInputStatus::kFinished) {
          break;
        }
        if (status == NavigationInputStatus::kWaiting) {
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
          continue;
        }
        auto frame = std::make_shared<PendingFrame>(std::move(input));
        if (!slam_queue.push(frame, stop, signal_requested)
            || !preprocess_queue.push(frame, stop, signal_requested)
            || !terrain_queue.push(frame, stop, signal_requested)) {
          break;
        }
      }

      if (signal_requested()) {
        workers.requestStop();
      }
    } catch (...) {
      workers.fail(std::current_exception());
    }

    slam_queue.close();
    preprocess_queue.close();
    terrain_queue.close();
    if (!workers.stopFlag()) {
      for (const auto worker : input_workers) {
        workers.join(worker);
      }
      workers.requestStop();
    }
    workers.joinAll();
    workers.rethrowIfFailed();
  }

  void runLiveMapping(pure::app::NavigationRuntime& runtime,
                      pure::app::NavigationBackend& backend) {
    auto last_input = std::chrono::steady_clock::now();
    while (!pure::app::stopping) {
      pure::core::LocalizationInput input;
      const auto status = backend.next(input);
      if (status == pure::app::NavigationInputStatus::kFinished) {
        break;
      }
      if (status == pure::app::NavigationInputStatus::kScan) {
        runtime.process(input);
        last_input = std::chrono::steady_clock::now();
        if (input.scan.header.sequence == 1
            || input.scan.header.sequence % 50 == 0) {
          const auto state = runtime.debugSnapshot().state;
          PN_LOG_INFO("slam", "scan=", input.scan.header.sequence,
                      " points=", input.scan.points.size(),
                      " state=", static_cast<int>(state.state), " pos=(",
                      state.pose.position.x(), ", ", state.pose.position.y(),
                      ", ", state.pose.position.z(), ")");
        }
      } else {
        if (std::chrono::steady_clock::now() - last_input
            > std::chrono::seconds(5)) {
          PN_LOG_WARN("slam",
                      "waiting for synchronized scan; check driver, lidar "
                      "network and IMU stream");
          last_input = std::chrono::steady_clock::now();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
    }
  }
}  // namespace
