#include "neupan/solver.hpp"

#include <poll.h>
#include <spawn.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>

#include "nav_common/terrain_guard.hpp"

namespace pure::planner::detail {
  using namespace core;
  namespace {
    // 只投影车体高度内的占据体素。未知区域仍由 VolumeGuard 拒绝。
    std::vector<Vec3d> occupied(const PlanningInput& in) {
      const auto& v = *in.terrain.volume;
      const auto& start = in.state.pose.position;
      const double res = v.resolution_m;
      const auto index = [&](double p, int axis, size_t count) {
        return int(std::clamp(std::floor((p - v.origin[axis]) / res), 0.,
                              double(count - 1)));
      };
      const double range = 2 * in.robot.max_speed_mps + 1.;
      const int x1 = index(start.x() + range, 0, v.width);
      const int y1 = index(start.y() + range, 1, v.height);
      const int z1 = index(
          start.z() + in.robot.height_m + in.robot.safety_margin_m, 2, v.depth);
      std::vector<Vec3d> points;
      for (int y = index(start.y() - range, 1, v.height); y <= y1; ++y) {
        for (int x = index(start.x() - range, 0, v.width); x <= x1; ++x) {
          for (int z = index(start.z() + .01, 2, v.depth); z <= z1; ++z) {
            if (v.cells[(size_t(z) * v.height + y) * v.width + x]
                == Occupancy::kOccupied) {
              points.emplace_back(v.origin.x() + (x + .5) * res,
                                  v.origin.y() + (y + .5) * res, 0.);
              break;
            }
          }
        }
      }
      constexpr size_t limit = 100;
      if (points.size() > limit) {
        auto distance = [&](const Vec3d& p) {
          return (p - start).head<2>().squaredNorm();
        };
        std::partial_sort(points.begin(), points.begin() + limit, points.end(),
                          [&](const Vec3d& a, const Vec3d& b) {
                            return distance(a) < distance(b);
                          });
        points.resize(limit);
      }
      return points;
    }
  }  // namespace
  NeuPanSolver::NeuPanSolver() {
    int pair[2];
    if (socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0, pair) != 0) {
      throw std::runtime_error("NeuPAN socketpair failed");
    }
    // 子进程只用标准输入的双向套接字通讯，上游日志不会混入响应。
    posix_spawn_file_actions_t actions;
    int error = posix_spawn_file_actions_init(&actions);
    if (!error) {
      error = posix_spawn_file_actions_adddup2(&actions, pair[1], STDIN_FILENO);
      if (!error) {
        char python[] = PURE_NAV_NEUPAN_PYTHON;
        char script[] = PURE_NAV_NEUPAN_WORKER;
        char isolated[] = "-I";
        char* args[] = {python, isolated, script, nullptr};
        error = posix_spawn(&pid_, python, &actions, nullptr, args, environ);
      }
      posix_spawn_file_actions_destroy(&actions);
    }
    close(pair[1]);
    socket_ = pair[0];
    if (error) {
      close(socket_);
      throw std::runtime_error(
          "Run bash scripts/experiments/neupan_replay/install.sh to install "
          "NeuPAN");
    }
    if (receive(30000) != "ready") {
      stop();
      throw std::runtime_error(
          "NeuPAN initialization failed; check Python environment and upstream "
          "checkout");
    }
  }
  NeuPanSolver::~NeuPanSolver() {
    stop();
  }
  void NeuPanSolver::stop() {
    if (socket_ >= 0) {
      close(socket_);
      socket_ = -1;
    }
    if (pid_ > 0) {
      int result;
      do {
        result = waitpid(pid_, nullptr, WNOHANG);
      } while (result < 0 && errno == EINTR);
      if (result == 0) {
        kill(pid_, SIGKILL);
        while (waitpid(pid_, nullptr, 0) < 0 && errno == EINTR) {
        }
      }
      pid_ = -1;
    }
  }
  std::string NeuPanSolver::receive(int timeout_ms) {
    pollfd event{socket_, POLLIN, 0};
    char buf[4096];
    using namespace std::chrono;
    const auto deadline = steady_clock::now() + milliseconds(timeout_ms);
    while (steady_clock::now() < deadline) {
      const auto remaining = ceil<milliseconds>(deadline - steady_clock::now());
      const int ready = poll(&event, 1, std::max(0, int(remaining.count())));
      if (ready < 0 && errno == EINTR) {
        continue;
      }
      if (ready <= 0 || !(event.revents & POLLIN)) {
        break;
      }
      const auto n = recv(socket_, buf, sizeof(buf), MSG_TRUNC | MSG_DONTWAIT);
      if (n < 0 && errno == EINTR) {
        continue;
      }
      if (n > 0 && size_t(n) <= sizeof(buf)) {
        return {buf, size_t(n)};
      }
      break;
    }
    std::cerr << "NeuPAN worker unavailable or timed out (" << timeout_ms
              << " ms); reinitialize planner to retry\n";
    stop();
    return {};
  }
  std::vector<TrajectoryPoint> NeuPanSolver::solve(
      const PlanningInput& in, const std::vector<Vec3d>& guide, double speed) {
    if (socket_ < 0 || guide.size() < 2 || guide.size() > 2048
        || !std::isfinite(speed) || speed <= 0) {
      return {};
    }
    const auto& start = guide.front();
    const auto obstacles = occupied(in);
    std::ostringstream request;
    request.imbue(std::locale::classic());
    request << std::setprecision(12) << in.robot.length_m << ' '
            << in.robot.width_m << ' ' << speed << ' '
            << navigation::detail::yaw(in.state.pose) << ' ' << guide.size();
    for (const auto* group : {&guide, &obstacles}) {
      for (const auto& p : *group) {
        request << ' ' << p.x() - start.x() << ' ' << p.y() - start.y();
      }
    }
    auto data = request.str();
    iovec payload{data.data(), data.size()};
    msghdr message{};
    message.msg_iov = &payload;
    message.msg_iovlen = 1;
    ssize_t sent;
    do {
      sent = sendmsg(socket_, &message, MSG_NOSIGNAL | MSG_DONTWAIT);
    } while (sent < 0 && errno == EINTR);
    if (sent != ssize_t(data.size())) {
      std::cerr << "NeuPAN send failed: " << std::strerror(errno) << '\n';
      stop();
      return {};
    }
    std::istringstream response(receive(180));
    response.imbue(std::locale::classic());
    std::vector<TrajectoryPoint> samples(11);
    for (size_t i = 0; i < samples.size(); ++i) {
      auto& p = samples[i];
      Vec3d delta = Vec3d::Zero();
      auto& v = p.linear_velocity;
      if (!(response >> delta.x() >> delta.y() >> v.x() >> v.y())
          || !delta.allFinite() || !v.allFinite()
          || delta.norm() > 2 * speed + 1e-5 || v.norm() > speed + 1e-4
          || (!i && delta.norm() > 1e-4)) {
        return {};
      }
      p.time_from_start_s = .1 * i;
      p.pose.position = start;
      if (i) {
        p.pose.position += delta;
        if ((p.pose.position - samples[i - 1].pose.position).norm()
            > .1 * speed + 1e-5) {
          return {};
        }
      }
      if (v.norm() > speed) {
        v *= speed / v.norm();
      }
    }
    if (!(response >> std::ws).eof()) {
      return {};
    }
    return samples;
  }
}  // namespace pure::planner::detail
