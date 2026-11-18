#include "nav_common/runtime/navigation_execution.hpp"
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <future>
#include <thread>

namespace pure::app {
namespace {
// Bounded FIFO with backpressure: never drop SLAM scans/IMU integration history.
// Closing drains normally; cancellation wakes via bounded waits on the stop flag.
template<class T> class Queue {
public:
  bool push(T value, const std::atomic<bool>& stop, const std::function<bool()>& cancelled) {
    std::unique_lock<std::mutex> lock(mutex_);
    while (!closed_ && !stop && !cancelled() && items_.size() == 2) cv_.wait_for(lock, std::chrono::milliseconds(10));
    if (closed_ || stop || cancelled()) return false;
    items_.push_back(std::move(value)); cv_.notify_all(); return true;
  }
  bool pop(T& value, const std::atomic<bool>& stop) {
    std::unique_lock<std::mutex> lock(mutex_);
    while (!closed_ && !stop && items_.empty()) cv_.wait_for(lock, std::chrono::milliseconds(10));
    if (stop || items_.empty()) return false;
    value = std::move(items_.front()); items_.pop_front(); cv_.notify_all(); return true;
  }
  void close() { std::lock_guard<std::mutex> lock(mutex_); closed_ = true; cv_.notify_all(); }
private:
  std::mutex mutex_;
  std::condition_variable cv_;
  std::deque<T> items_;
  bool closed_{false};
};
struct Frame {
  explicit Frame(core::LocalizationInput scan) : input(std::move(scan)) {}
  const core::LocalizationInput input;
  std::promise<core::NavigationState> state;
  std::promise<core::LocalizationInput> prepared;
};
using Clock = std::chrono::steady_clock;
template<class F> void periodic(double hz, const std::atomic<bool>& stop, F tick) {
  const auto period = std::chrono::duration<double>(1 / hz);
  auto previous = Clock::now();
  while (!stop) {
    const auto now = Clock::now();
    tick(now, std::chrono::duration<double>(now - previous).count());
    previous = now;
    // Skip missed deadlines; never burst to catch up after an expensive algorithm.
    const auto deadline = now + period;
    while (!stop) {
      const auto remaining = std::chrono::duration<double>(deadline - Clock::now());
      if (remaining.count() <= 0) break;
      std::this_thread::sleep_for(std::min(remaining, std::chrono::duration<double>(.01)));
    }
  }
}
}
void runNavigation(NavigationRuntime& runtime, const NavigationConfig& config,
                   NavigationBackend& backend, const std::function<bool()>& stop_requested) {
  if (!config.autonomous) throw std::invalid_argument("threaded navigation requires autonomous mode");
  for (const auto hz : {config.decision_hz, config.global_planning_hz,
                        config.local_planning_hz, runtime.controllerFrequency()})
    if (!std::isfinite(hz) || hz <= 0 || hz > 10000)
      throw std::invalid_argument("worker frequency must be in (0,10000] Hz");
  using Work = std::shared_ptr<Frame>;
  Queue<Work> slam_queue, preprocess_queue, terrain_queue;
  std::atomic<bool> stop{false};
  std::mutex error_mutex;
  std::exception_ptr error;
  auto fail = [&] {
    std::lock_guard<std::mutex> lock(error_mutex);
    if (!error) error = std::current_exception();
    stop = true;
  };
  std::vector<std::thread> workers;
  workers.reserve(7);
  auto launch = [&](auto work) {
    workers.emplace_back([&, work] { try { work(); } catch (...) { fail(); } });
  };
  try {
    // Module workers are siblings managed by this coordinator. Perception has
    // two stages; the planning module has independent global/local workers.
    launch([&] {
      Work frame;
      while (slam_queue.pop(frame, stop)) frame->state.set_value(runtime.localize(frame->input));
    });
    launch([&] {
      Work frame;
      while (preprocess_queue.pop(frame, stop)) frame->prepared.set_value(runtime.preprocess(frame->input));
    });
    launch([&] {
      Work frame;
      while (terrain_queue.pop(frame, stop)) {
        auto state = frame->state.get_future();
        auto prepared = frame->prepared.get_future();
        while (!stop && state.wait_for(std::chrono::milliseconds(10)) != std::future_status::ready) {}
        while (!stop && prepared.wait_for(std::chrono::milliseconds(10)) != std::future_status::ready) {}
        if (stop) break;
        runtime.perceive(prepared.get(), state.get());
      }
    });
    launch([&] { periodic(config.decision_hz, stop, [&](auto, double) { runtime.decide(); }); });
    launch([&] { periodic(config.global_planning_hz, stop, [&](auto, double) { runtime.planGlobal(); }); });
    launch([&] { periodic(config.local_planning_hz, stop, [&](auto, double) { runtime.planLocal(); }); });
    launch([&] {
      periodic(runtime.controllerFrequency(), stop, [&](auto now, double dt) {
        const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
        backend.publish(runtime.control(ns, dt));
      });
    });
    while (!stop && !stop_requested()) {
      core::LocalizationInput input;
      const auto status = backend.next(input);
      if (status == NavigationBackend::InputStatus::kFinished) break;
      if (status == NavigationBackend::InputStatus::kScan) {
        auto frame = std::make_shared<Frame>(std::move(input));
        if (!slam_queue.push(frame, stop, stop_requested) || !preprocess_queue.push(frame, stop, stop_requested)
            || !terrain_queue.push(frame, stop, stop_requested)) break;
      } else std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    if (stop_requested()) stop = true;
  } catch (...) { fail(); }
  slam_queue.close(); preprocess_queue.close(); terrain_queue.close();
  // On EOF, drain the admitted scans before stopping periodic workers.
  for (std::size_t i = 0; i < std::min<std::size_t>(3, workers.size()); ++i) workers[i].join();
  stop = true;
  for (std::size_t i = 3; i < workers.size(); ++i) workers[i].join();
  try {
    core::ChassisCommand command;
    command.header.frame = core::Frame::kBase;
    backend.publish(command);
  } catch (...) { fail(); }
  if (error) std::rethrow_exception(error);
}
} // namespace pure::app
