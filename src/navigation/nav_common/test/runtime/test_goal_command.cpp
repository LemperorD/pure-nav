#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <iostream>

#include "nav_common/decision/goal_command.hpp"

void check(bool value) {
  if (!value) {
    throw std::runtime_error("goal mailbox contract failed");
  }
}
int main() {
  const auto path = std::filesystem::temp_directory_path()
                  / ("pure-goal-" + std::to_string(getpid()) + ".json");
  try {
    pure::app::GoalMailbox mailbox(100000);
    pure::core::NavigationState state;
    state.header = {1000000000, 1, 7, pure::core::Frame::kMap};
    state.state = pure::core::LocalizationState::kTracking;
    state.valid_until_ns = 2000000000;
    check(!mailbox.poll(path, state, 100000, 1000000000));
    auto write = [&](int id, const char* action, int session = 7,
                     int frame = 1) {
      std::ofstream out(path);
      out << "{\"version\":1,\"task_id\":\"" << id << "\",\"session\":\""
          << session << "\",\"frame\":" << frame
          << ",\"issued_ms\":100000,\"expires_ms\":110000,"
          << "\"action\":\"" << action
          << "\",\"x\":2,\"y\":3,\"z\":0,\"yaw\":0.5}";
    };
    write(9, "go");
    pure::app::GoalMailbox restarted(100001);
    check(!restarted.poll(path, state, 100002, 1000000000));
    check(restarted.status() == "rejected");
    write(10, "go");
    auto goal = mailbox.poll(path, state, 100000, 1000000000);
    check(goal && goal->task_id == 10
          && goal->task == pure::core::NavigationTask::kGoTo);
    check((goal->target.position - pure::core::Vec3d(2, 3, 0)).norm() < 1e-9);
    check(goal->valid_until_ns == 1500000000 && mailbox.status() == "accepted");
    // The same command refreshes a lease without changing task geometry/id.
    check(mailbox.poll(path, state, 101000, 1020000000)->task_id == 10);
    write(11, "go", 8);
    check(mailbox.poll(path, state, 101000, 1020000000)->task
          == pure::core::NavigationTask::kHold);
    check(mailbox.status() == "rejected");
    write(12, "go");
    check(mailbox.poll(path, state, 101000, 1020000000)->task
          == pure::core::NavigationTask::kGoTo);
    write(13, "cancel");
    check(mailbox.poll(path, state, 101000, 1020000000)->task
          == pure::core::NavigationTask::kHold);
    write(14, "go");
    check(mailbox.poll(path, state, 101000, 1020000000)->task
          == pure::core::NavigationTask::kGoTo);
    check(mailbox.poll(path, state, 110000, 1030000000)->task
          == pure::core::NavigationTask::kHold);
    check(mailbox.status() == "expired");
    write(15, "go");
    mailbox.poll(path, state, 101000, 1020000000);
    state.header.session++;
    check(mailbox.poll(path, state, 101001, 1020000000)->task
          == pure::core::NavigationTask::kHold);
    check(mailbox.status() == "session_changed");
    std::ofstream(path) << std::string(5000, 'x');
    check(mailbox.poll(path, state, 101002, 1020000000)->task
          == pure::core::NavigationTask::kHold);
    std::filesystem::remove(path);
    check(mailbox.poll(path, state, 101002, 1020000000)->task
          == pure::core::NavigationTask::kHold);
    std::cout << "Goal reception, cancel, lease, session and malformed "
                 "requests passed\n";
    return 0;
  } catch (const std::exception& e) {
    std::filesystem::remove(path);
    std::cerr << e.what() << '\n';
    return 1;
  }
}
