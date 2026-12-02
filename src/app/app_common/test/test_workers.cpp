#include <chrono>
#include <future>
#include <iostream>
#include <stdexcept>

#include "app_common/bounded_queue.hpp"
#include "app_common/periodic_worker.hpp"
#include "app_common/worker_group.hpp"

using namespace std::chrono_literals;

namespace {

  void check(bool value) {
    if (!value) {
      throw std::runtime_error("worker helper check failed");
    }
  }

  void checkQueueBackpressure() {
    pure::app::BoundedQueue<int> queue(1);
    std::atomic<bool> stop{false};
    const auto never_cancelled = [] { return false; };
    check(queue.push(1, stop, never_cancelled));

    std::promise<void> started;
    auto producer = std::async(std::launch::async, [&] {
      started.set_value();
      return queue.push(2, stop, never_cancelled);
    });
    started.get_future().wait();
    const auto blocked = producer.wait_for(30ms);

    int value = 0;
    check(queue.pop(value, stop) && value == 1);
    check(producer.get() && blocked == std::future_status::timeout);
    queue.close();
    check(queue.pop(value, stop) && value == 2);
    check(!queue.pop(value, stop));
    check(!queue.push(3, stop, never_cancelled));
  }

  void checkCancellation() {
    pure::app::BoundedQueue<int> queue(1);
    std::atomic<bool> stop{false};
    const auto never_cancelled = [] { return false; };
    check(queue.push(1, stop, never_cancelled));

    auto producer = std::async(std::launch::async, [&] {
      return queue.push(2, stop, never_cancelled);
    });
    stop = true;
    check(producer.wait_for(500ms) == std::future_status::ready);
    check(!producer.get());
  }

  void checkWorkerFailure() {
    pure::app::BoundedQueue<int> queue(1);
    pure::app::WorkerGroup workers;
    std::promise<void> started;

    workers.launch([&] {
      int value;
      started.set_value();
      queue.pop(value, workers.stopFlag());
    });
    started.get_future().wait();
    workers.launch([] { throw std::runtime_error("expected worker failure"); });
    workers.joinAll();
    check(workers.stopFlag());

    bool rejected = false;
    try {
      workers.rethrowIfFailed();
    } catch (const std::runtime_error& error) {
      rejected = std::string(error.what()) == "expected worker failure";
    }
    check(rejected);
  }

  void checkScopeExitAndPeriodicStop() {
    std::atomic<int> ticks{0};
    std::promise<void> started;
    {
      pure::app::WorkerGroup workers;
      workers.launch([&] {
        pure::app::runPeriodic(100, workers.stopFlag(), [&](auto, double) {
          if (++ticks == 1) {
            started.set_value();
          }
        });
      });
      started.get_future().wait();
    }
    check(ticks >= 1);
  }

}  // namespace

int main() {
  try {
    checkQueueBackpressure();
    checkCancellation();
    checkWorkerFailure();
    checkScopeExitAndPeriodicStop();
    std::cout << "worker helper tests passed\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
