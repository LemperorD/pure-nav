// bench_shared_ring.cpp —— 跨进程共享内存环基准：flock(v1) vs seqlock(v2)
//
// 用法：
//   bench_shared_ring run  --impl flock|seqlock --name /bn --messages N
//                          [--bytes 2048|64] [--writers W] [--capacity C]
//       父进程建环并先 fork 消费者（管道握手就绪），再 fork W 个写者子进程，
//       同时写入；两侧打印吞吐，校验 收到数+漏读数 == 写入总数。
//   bench_shared_ring ping --impl flock|seqlock --name /bn --messages N
//                          [--bytes 2048|64]
//       父进程写 A 环，子进程回显到 B
//       环，父进程统计往返延迟（窗口=1，无覆盖）。
//   bench_shared_ring spam --impl flock|seqlock --name /bn --messages N
//                          [--bytes 2048|64]
//       无消费者裸写，度量发布路径本身的吞吐上限。

#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "shared_ring_buffer.hpp"
#include "shared_ring_buffer_flock.hpp"

namespace {
  using Clock = std::chrono::steady_clock;
  using pure::common::SharedRingBuffer;
  using pure::common::SharedRingBufferFlock;

  // 与 LivoxMessage 同量级的 2KB 消息，以及 64B 小消息。
  struct Msg2K {
    std::uint64_t seq{0};
    std::uint64_t stamp_ns{0};
    std::uint8_t payload[2032]{};
  };
  struct Msg64 {
    std::uint64_t seq{0};
    std::uint64_t stamp_ns{0};
    std::uint8_t payload[48]{};
  };
  static_assert(sizeof(Msg2K) == 2048, "Msg2K must be 2048 bytes");
  static_assert(sizeof(Msg64) == 64, "Msg64 must be 64 bytes");

  std::uint64_t nowNs() {
    return static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            Clock::now().time_since_epoch())
            .count());
  }

  struct Options {
    std::string mode;
    std::string impl;
    std::string name = "/pure_nav_bench_ring";
    std::uint64_t messages = 1000000;
    std::size_t bytes = 2048;
    std::size_t writers = 1;
    std::size_t capacity = 1024;
  };

  bool parse(Options& o, int argc, char** argv) {
    if (argc < 2) {
      return false;
    }
    o.mode = argv[1];
    for (int i = 2; i < argc; ++i) {
      const std::string arg(argv[i]);
      auto next = [&](const char* what) -> const char* {
        if (i + 1 >= argc) {
          std::fprintf(stderr, "%s 缺少参数\n", what);
          std::exit(2);
        }
        return argv[++i];
      };
      if (arg == "--impl") {
        o.impl = next("--impl");
      } else if (arg == "--name") {
        o.name = next("--name");
      } else if (arg == "--messages") {
        o.messages = std::stoull(next("--messages"));
      } else if (arg == "--bytes") {
        o.bytes = static_cast<std::size_t>(std::stoi(next("--bytes")));
      } else if (arg == "--writers") {
        o.writers = static_cast<std::size_t>(std::stoi(next("--writers")));
      } else if (arg == "--capacity") {
        o.capacity = static_cast<std::size_t>(std::stoi(next("--capacity")));
      } else {
        return false;
      }
    }
    if (o.impl != "flock" && o.impl != "seqlock") {
      std::fprintf(stderr, "--impl 必须是 flock 或 seqlock\n");
      return false;
    }
    if (o.bytes != 64 && o.bytes != 2048) {
      std::fprintf(stderr, "--bytes 只支持 64 或 2048\n");
      return false;
    }
    if (o.mode != "run" && o.mode != "ping" && o.mode != "spam") {
      std::fprintf(stderr, "模式必须是 run、ping 或 spam\n");
      return false;
    }
    return o.messages && o.capacity && o.writers && o.writers <= o.messages;
  }

  void usage() {
    std::fprintf(stderr,
                 "用法: bench_shared_ring run|ping|spam --impl flock|seqlock "
                 "--name /x --messages N [--bytes 2048|64] [--writers W] "
                 "[--capacity C]\n");
  }

  template <class Msg>
  void fillMsg(Msg& msg, std::uint64_t seq) {
    msg.seq = seq;
    msg.stamp_ns = nowNs();
    std::memset(msg.payload, static_cast<unsigned char>(seq ^ msg.stamp_ns),
                sizeof(msg.payload));
  }

  template <class Ring, class Msg>
  int produceLoop(Ring& ring, std::uint64_t begin, std::uint64_t count) {
    Msg msg{};
    const auto t0 = Clock::now();
    for (std::uint64_t i = 0; i < count; ++i) {
      fillMsg(msg, begin + i);
      ring.write(msg);
    }
    const auto t1 = Clock::now();
    const double secs = std::chrono::duration<double>(t1 - t0).count();
    const double rate = static_cast<double>(count) / secs;
    std::printf("producer[%d]: %llu msgs %.3f s -> %.0f msg/s, %.1f MB/s\n",
                static_cast<int>(::getpid()),
                static_cast<unsigned long long>(count), secs, rate,
                rate * sizeof(Msg) / 1e6);
    std::fflush(stdout);
    return 0;
  }

  template <class Ring, class Msg>
  int consumeLoop(Ring& ring, std::uint64_t expect, bool sequential) {
    Msg msg{};
    std::uint64_t received = 0;
    std::uint64_t missed_total = 0;
    std::uint64_t mismatches = 0;
    std::uint64_t last_seq = 0;
    bool have_last = false;
    const auto t0 = Clock::now();
    while (received + missed_total < expect) {
      std::uint64_t missed = 0;
      if (ring.read(msg, &missed)) {
        ++received;
        const auto tag = static_cast<unsigned char>(msg.seq ^ msg.stamp_ns);
        if (msg.seq >= expect
            || !std::all_of(std::begin(msg.payload), std::end(msg.payload),
                            [tag](auto byte) { return byte == tag; })) {
          ++mismatches;
        }
        if (sequential) {
          // 序号回退/重复 = 旧槽内容被误读（真实损坏）；无缺口却跳号同样非法。
          if (have_last && msg.seq <= last_seq) {
            ++mismatches;
          }
          if (have_last && missed == 0 && msg.seq != last_seq + 1) {
            ++mismatches;
          }
        }
        last_seq = msg.seq;
        have_last = true;
      }
      missed_total += missed;
      if (Clock::now() - t0 > std::chrono::seconds(60)) {
        std::fprintf(stderr, "consumer 超时: received=%llu missed=%llu/%llu\n",
                     static_cast<unsigned long long>(received),
                     static_cast<unsigned long long>(missed_total),
                     static_cast<unsigned long long>(expect));
        return 1;
      }
    }
    const auto t1 = Clock::now();
    const double secs = std::chrono::duration<double>(t1 - t0).count();
    const double rate = static_cast<double>(received) / secs;
    const bool intact = received + missed_total == expect && mismatches == 0;
    std::printf(
        "consumer[%d]: %llu msgs %.3f s -> %.0f msg/s, %.1f MB/s, "
        "missed=%llu, mismatch=%llu, 总数校验=%s\n",
        static_cast<int>(::getpid()), static_cast<unsigned long long>(received),
        secs, rate, rate * sizeof(Msg) / 1e6,
        static_cast<unsigned long long>(missed_total),
        static_cast<unsigned long long>(mismatches), intact ? "OK" : "FAIL");
    std::fflush(stdout);
    return intact ? 0 : 1;
  }

  // 消费者先连接并握手就绪，写者再启动，避免慢启动导致大量覆盖误报。
  template <template <class> class RingT, class Msg>
  pid_t spawnConsumer(const std::string& name, std::size_t capacity,
                      std::uint64_t expect, int ready_fd, bool sequential) {
    const pid_t pid = ::fork();
    if (pid != 0) {
      return pid;
    }
    try {
      RingT<Msg> reader(name, capacity, false);
      const char ok = 'r';
      if (::write(ready_fd, &ok, 1) != 1) {
        ::_exit(1);
      }
      ::_exit(consumeLoop<RingT<Msg>, Msg>(reader, expect, sequential));
    } catch (const std::exception& e) {
      std::fprintf(stderr, "consumer: %s\n", e.what());
      ::_exit(1);
    }
  }

  template <template <class> class RingT, class Msg>
  int runThroughputImpl(const Options& o) {
    const std::uint64_t per_writer = o.messages / o.writers;
    // 父进程持有所有者连接，保证环在子进程启动前已存在。
    RingT<Msg> owner(o.name, o.capacity, true);
    int ready_fds[2];
    if (::pipe(ready_fds) != 0) {
      std::perror("pipe");
      return 1;
    }
    pid_t consumer = spawnConsumer<RingT, Msg>(o.name, o.capacity, o.messages,
                                               ready_fds[1], o.writers == 1);
    ::close(ready_fds[1]);
    char ready = 0;
    if (::read(ready_fds[0], &ready, 1) != 1) {
      std::fprintf(stderr, "consumer 未就绪\n");
      ::close(ready_fds[0]);
      return 1;
    }
    ::close(ready_fds[0]);

    std::vector<pid_t> writers;
    for (std::size_t w = 0; w < o.writers; ++w) {
      const pid_t pid = ::fork();
      if (pid == 0) {
        try {
          const std::uint64_t begin = per_writer * w;
          RingT<Msg> ring(o.name, o.capacity, false);
          ::_exit(produceLoop<RingT<Msg>, Msg>(
              ring, begin,
              w + 1 == o.writers ? o.messages - begin : per_writer));
        } catch (const std::exception& e) {
          std::fprintf(stderr, "writer: %s\n", e.what());
          ::_exit(1);
        }
      }
      writers.push_back(pid);
    }

    int status = 0;
    int failed = 0;
    ::waitpid(consumer, &status, 0);
    if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
      ++failed;
    }
    for (const pid_t pid : writers) {
      ::waitpid(pid, &status, 0);
      if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
        ++failed;
      }
    }
    return failed ? 1 : 0;
  }

  template <template <class> class RingT>
  int runThroughput(const Options& o) {
    return o.bytes == 2048 ? runThroughputImpl<RingT, Msg2K>(o)
                           : runThroughputImpl<RingT, Msg64>(o);
  }

  template <template <class> class RingT>
  int runSpam(const Options& o) {
    if (o.bytes == 2048) {
      RingT<Msg2K> ring(o.name, o.capacity, true);
      return produceLoop<RingT<Msg2K>, Msg2K>(ring, 0, o.messages);
    }
    RingT<Msg64> ring(o.name, o.capacity, true);
    return produceLoop<RingT<Msg64>, Msg64>(ring, 0, o.messages);
  }

  // 空读时的等待策略：纯 pause 自旋（约 10ms 窗口），保证两侧实现都按同一
  // 策略测量握手延迟；仅在极端情况下让出调度器避免单核机器卡死。
  template <class Fn>
  inline void waitPoll(Fn&& tryOnce, int& spins) {
    for (;;) {
      if (tryOnce()) {
        return;
      }
      if (++spins >= (1 << 20)) {
        std::this_thread::yield();
        spins = 0;
      } else {
        pure::common::sharedRingSpinPause();
      }
    }
  }

  // 子进程：读 A 环回显到 B 环，直到 seq 覆盖全部消息。
  template <template <class> class RingT, class Msg>
  void echoLoop(const std::string& name, const std::string& ack_name,
                std::size_t capacity, std::uint64_t messages) {
    RingT<Msg> reader(name, capacity, false);
    RingT<Msg> writer(ack_name, capacity, false);
    Msg msg{};
    int spins = 0;
    for (;;) {
      waitPoll([&] { return reader.read(msg); }, spins);
      Msg reply{};
      reply.seq = msg.seq;
      reply.stamp_ns = msg.stamp_ns;
      writer.write(reply);
      if (msg.seq + 1 >= messages) {
        ::_exit(0);
      }
    }
  }

  template <template <class> class RingT, class Msg>
  int runPingImpl(const Options& o) {
    const std::string ack_name = o.name + "_ack";
    RingT<Msg> ring(o.name, o.capacity, true);
    RingT<Msg> ack(ack_name, o.capacity, true);
    const pid_t child = ::fork();
    if (child == 0) {
      try {
        echoLoop<RingT, Msg>(o.name, ack_name, o.capacity, o.messages);
      } catch (const std::exception& e) {
        std::fprintf(stderr, "echo: %s\n", e.what());
        ::_exit(1);
      }
    }

    std::vector<double> rtts;
    rtts.reserve(o.messages);
    const auto t0 = Clock::now();
    int spins = 0;
    for (std::uint64_t i = 0; i < o.messages; ++i) {
      Msg msg{};
      fillMsg(msg, i);
      ring.write(msg);
      Msg reply{};
      waitPoll([&] { return ack.read(reply); }, spins);
      rtts.push_back(static_cast<double>(nowNs() - reply.stamp_ns) / 1e3);
    }
    const double secs =
        std::chrono::duration<double>(Clock::now() - t0).count();
    int status = 0;
    ::waitpid(child, &status, 0);
    std::sort(rtts.begin(), rtts.end());
    const auto percentile = [&](double p) {
      return rtts[static_cast<std::size_t>(p * (rtts.size() - 1))];
    };
    const double avg = std::accumulate(rtts.begin(), rtts.end(), 0.0)
                     / rtts.size();
    std::printf(
        "ping[%s %zuB]: N=%zu %.0f rt/s avg=%.1fus p50=%.1fus "
        "p99=%.1fus max=%.1fus\n",
        o.impl.c_str(), o.bytes, rtts.size(),
        static_cast<double>(rtts.size()) / secs, avg, percentile(0.5),
        percentile(0.99), rtts.back());
    return WIFEXITED(status) && WEXITSTATUS(status) == 0 ? 0 : 1;
  }

  template <template <class> class RingT>
  int runPing(const Options& o) {
    return o.bytes == 2048 ? runPingImpl<RingT, Msg2K>(o)
                           : runPingImpl<RingT, Msg64>(o);
  }
}  // namespace

int main(int argc, char** argv) try {
  Options options;
  if (!parse(options, argc, argv)) {
    usage();
    return 2;
  }
  int result = 0;
  if (options.mode == "spam") {
    result = options.impl == "flock" ? runSpam<SharedRingBufferFlock>(options)
                                     : runSpam<SharedRingBuffer>(options);
  } else if (options.mode == "run") {
    result = options.impl == "flock"
               ? runThroughput<SharedRingBufferFlock>(options)
               : runThroughput<SharedRingBuffer>(options);
  } else {
    result = options.impl == "flock" ? runPing<SharedRingBufferFlock>(options)
                                     : runPing<SharedRingBuffer>(options);
  }
  return result;
} catch (const std::exception& e) {
  std::fprintf(stderr, "%s\n", e.what());
  return 1;
}
