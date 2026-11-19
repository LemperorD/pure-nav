#include <algorithm>
#include <atomic>
#include <cmath>
#include <csignal>
#include <exception>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <thread>

#include "driver_monitor.hpp"

#ifdef PURE_NAV_DRIVER_UI_VISUAL
#include <pangolin/display/process.h>
#include <pangolin/pangolin.h>
#include <pangolin/plot/plotter.h>
#endif

namespace {
  namespace ui = pure::driver::test_ui;
  volatile std::sig_atomic_t interrupted = 0;

  void onSignal(int) {
    interrupted = 1;
  }

  double age(ui::Clock::time_point time) {
    if (time == ui::Clock::time_point{}) {
      return -1;
    }
    return std::chrono::duration<double>(ui::Clock::now() - time).count();
  }

  std::string channelStatus(ui::Clock::time_point time) {
    const auto seconds = age(time);
    if (seconds < 0) {
      return "WAITING";
    }
    return seconds < 1 ? "RECEIVING" : "STALE";
  }

  std::string vectorText(float x, float y, float z) {
    std::ostringstream text;
    text << std::fixed << std::setprecision(3) << x << ", " << y << ", " << z;
    return text.str();
  }

  void report(const ui::MonitorSnapshot& state) {
    std::cout << "shm=" << (state.attached ? "attached" : "waiting")
              << " messages=" << state.messages << " packets=" << state.packets
              << " imu=" << state.samples << " frames=" << state.frames
              << " points=" << state.cloud.size() << " missed=" << state.missed
              << " invalid=" << state.invalid
              << " time_rewinds=" << state.time_rewinds
              << " cloud=" << channelStatus(state.last_point)
              << " imu_status=" << channelStatus(state.last_imu)
              << " acc_m_s2=["
              << vectorText(state.imu.acc_x, state.imu.acc_y, state.imu.acc_z)
              << "] gyro_rad_s=["
              << vectorText(state.imu.gyro_x, state.imu.gyro_y,
                            state.imu.gyro_z)
              << "]";
    if (!state.error.empty()) {
      std::cout << " error=" << state.error;
    }
    std::cout << std::endl;
  }

  // 消费线程独立于 OpenGL；暂停显示或拖动窗口不会停止共享内存读取。
  class Consumer {
  public:
    explicit Consumer(ui::DriverMonitor& monitor)
        : thread_([this, &monitor] {
            try {
              while (!stop_.load()) {
                monitor.poll();
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
              }
            } catch (...) {
              failure_ = std::current_exception();
              stop_.store(true);
            }
          }) {
    }
    ~Consumer() {
      join();
    }
    bool stopped() const {
      return stop_.load();
    }
    void check() {
      join();
      if (failure_) {
        std::rethrow_exception(failure_);
      }
    }

  private:
    void join() {
      stop_.store(true);
      if (thread_.joinable()) {
        thread_.join();
      }
    }
    std::atomic<bool> stop_{false};
    std::exception_ptr failure_;
    std::thread thread_;
  };

  bool expired(ui::Clock::time_point start, double duration) {
    return duration > 0 && age(start) >= duration;
  }

#ifdef PURE_NAV_DRIVER_UI_VISUAL
  void runVisual(ui::DriverMonitor& monitor, const Consumer& consumer,
                 double duration, const std::string& screenshot) {
    constexpr auto title = "Pure Nav | Driver SHM Test";
    pangolin::Params options;
    options.Set("default_font_size", 14);
    pangolin::CreateWindowAndBind(title, 1440, 900, options);
    // EGL 离屏窗口不会发送初始 resize 事件，显式初始化视口。
    pangolin::process::Resize(1440, 900);
    struct WindowCleanup {
      ~WindowCleanup() {
        pangolin::DestroyWindow("Pure Nav | Driver SHM Test");
      }
    } cleanup;
    pangolin::CreatePanel("ui").SetBounds(0, 1, 0, pangolin::Attach::Pix(340));
    pangolin::Var<bool> pause("ui.Pause display", false, true);
    pangolin::Var<bool> reset("ui.Reset camera", false, false);
    pangolin::Var<std::string> shm("ui.SHM", "WAITING");
    pangolin::Var<std::string> cloud_status("ui.Cloud", "WAITING");
    pangolin::Var<std::string> imu_status("ui.IMU", "WAITING");
    pangolin::Var<std::string> messages("ui.Messages", "0");
    pangolin::Var<std::string> packets("ui.Point packets", "0");
    pangolin::Var<std::string> samples("ui.IMU samples", "0");
    pangolin::Var<std::string> rates("ui.Packets IMU per sec", "0, 0");
    pangolin::Var<std::string> frames("ui.Frames points", "0, 0");
    pangolin::Var<std::string> missed("ui.SHM overwritten", "0");
    pangolin::Var<std::string> invalid("ui.Invalid rewinds", "0, 0");
    pangolin::Var<std::string> acceleration("ui.Acc m_s2 XYZ", "0, 0, 0");
    pangolin::Var<std::string> gyro("ui.Gyro rad_s XYZ", "0, 0, 0");
    pangolin::Var<std::string> gravity("ui.Acc magnitude m_s2", "0");
    pangolin::Var<std::string> stamps("ui.Point stamp ns", "0");
    pangolin::Var<std::string> imu_stamp("ui.IMU stamp ns", "0");
    pangolin::Var<std::string> time_type("ui.SDK time type", "0");
    pangolin::Var<std::string> ages("ui.Cloud IMU age sec", "-1, -1");
    pangolin::Var<std::string> error("ui.Connection error", "");

    const auto home = pangolin::ModelViewLookAt(8, -12, 10, 0, 0, 0,
                                                pangolin::AxisZ);
    pangolin::OpenGlRenderState camera(
        pangolin::ProjectionMatrix(1100, 600, 650, 650, 550, 300, .05, 300),
        home);
    auto& view = pangolin::CreateDisplay()
                     .SetBounds(.34, 1, pangolin::Attach::Pix(340), 1)
                     .SetHandler(new pangolin::Handler3D(camera));
    pangolin::DataLog acc_log, gyro_log;
    acc_log.SetLabels({"Acc X (m/s^2)", "Acc Y (m/s^2)", "Acc Z (m/s^2)"});
    gyro_log.SetLabels({"Gyro X (rad/s)", "Gyro Y (rad/s)", "Gyro Z (rad/s)"});
    pangolin::Plotter acc_plot(&acc_log, 0, 1000, -15, 15, 200, 5);
    pangolin::Plotter gyro_plot(&gyro_log, 0, 1000, -2, 2, 200, .5);
    acc_plot.SetBounds(.17, .34, pangolin::Attach::Pix(340), 1);
    gyro_plot.SetBounds(0, .17, pangolin::Attach::Pix(340), 1);
    acc_plot.Track("$i");
    gyro_plot.Track("$i");
    pangolin::DisplayBase().AddDisplay(acc_plot);
    pangolin::DisplayBase().AddDisplay(gyro_plot);

    const auto start = ui::Clock::now();
    auto update = start;
    auto rate_time = start;
    uint64_t old_packets = 0, old_samples = 0, logged_samples = 0;
    std::size_t log_size = 0;
    bool captured = false;
    ui::MonitorSnapshot shown;
    while (!pangolin::ShouldQuit() && !interrupted && !consumer.stopped()
           && !expired(start, duration)) {
      const auto now = ui::Clock::now();
      if (now >= update) {
        update = now + std::chrono::milliseconds(100);
        const auto state = monitor.snapshot();
        shm = state.attached ? "ATTACHED" : "WAITING";
        cloud_status = channelStatus(state.last_point);
        imu_status = channelStatus(state.last_imu);
        messages = std::to_string(state.messages);
        packets = std::to_string(state.packets);
        samples = std::to_string(state.samples);
        frames = std::to_string(state.frames) + ", "
               + std::to_string(state.cloud.size());
        missed = std::to_string(state.missed);
        invalid = std::to_string(state.invalid) + ", "
                + std::to_string(state.time_rewinds);
        acceleration = vectorText(state.imu.acc_x, state.imu.acc_y,
                                  state.imu.acc_z);
        gyro = vectorText(state.imu.gyro_x, state.imu.gyro_y, state.imu.gyro_z);
        gravity = std::to_string(
            std::sqrt(state.imu.acc_x * state.imu.acc_x
                      + state.imu.acc_y * state.imu.acc_y
                      + state.imu.acc_z * state.imu.acc_z));
        stamps = std::to_string(state.point_stamp_ns);
        imu_stamp = std::to_string(state.imu.timestamp_ns);
        time_type = std::to_string(state.time_type);
        ages = std::to_string(age(state.last_point)) + ", "
             + std::to_string(age(state.last_imu));
        error = state.error;
        const double elapsed =
            std::chrono::duration<double>(now - rate_time).count();
        if (elapsed >= 1) {
          rates = std::to_string((state.packets - old_packets) / elapsed) + ", "
                + std::to_string((state.samples - old_samples) / elapsed);
          old_packets = state.packets;
          old_samples = state.samples;
          rate_time = now;
        }
        if (!pause.Get()) {
          shown = state;
          // 图形日志有界；横轴为已读取的样本索引，不假设设备时基是 Unix 时间。
          if (log_size >= 10000) {
            acc_log.Clear();
            gyro_log.Clear();
            log_size = 0;
          }
          auto index = state.samples - state.history.size();
          for (const auto& sample : state.history) {
            if (++index > logged_samples) {
              acc_log.Log(sample.acc_x, sample.acc_y, sample.acc_z);
              gyro_log.Log(sample.gyro_x, sample.gyro_y, sample.gyro_z);
              ++log_size;
            }
          }
          logged_samples = state.samples;
        }
      }
      if (pangolin::Pushed(reset)) {
        camera.SetModelViewMatrix(home);
      }
      glClearColor(.035f, .045f, .06f, 1);
      glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
      glEnable(GL_DEPTH_TEST);
      view.Activate(camera);
      glLineWidth(2);
      glBegin(GL_LINES);
      glColor3f(1, 0, 0);
      glVertex3f(0, 0, 0);
      glVertex3f(1, 0, 0);
      glColor3f(0, 1, 0);
      glVertex3f(0, 0, 0);
      glVertex3f(0, 1, 0);
      glColor3f(0, .4f, 1);
      glVertex3f(0, 0, 0);
      glVertex3f(0, 0, 1);
      glEnd();
      glPointSize(2);
      glBegin(GL_POINTS);
      const auto stride = std::max<std::size_t>(
          1, (shown.cloud.size() + 59999) / 60000);
      for (std::size_t i = 0; i < shown.cloud.size(); i += stride) {
        const auto& p = shown.cloud.points[i];
        if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
          const float intensity = std::clamp(p.intensity / 255.f, 0.f, 1.f);
          glColor3f(.2f + .8f * intensity, .8f, 1.f - .7f * intensity);
          glVertex3f(p.x, p.y, p.z);
        }
      }
      glEnd();
      glDisable(GL_DEPTH_TEST);
      if (!captured && !screenshot.empty() && age(start) >= .5) {
        pangolin::SaveWindowOnRender(screenshot);
        captured = true;
      }
      pangolin::FinishFrame();
      std::this_thread::sleep_for(std::chrono::milliseconds(16));
    }
  }
#endif
}  // namespace

int main(int argc, char** argv) {
  try {
    std::filesystem::path config_path = pure::driver::defaultLivoxConfigPath();
    bool headless = false;
    double duration = 0;
    std::string screenshot;
    for (int i = 1; i < argc; ++i) {
      const std::string arg(argv[i]);
      if (arg == "--help") {
        std::cout << "Usage: test_driver_ui [--config livox.yaml] [--headless] "
                     "[--duration SECONDS] [--screenshot FILE.png]\n"
                     "Reads Livox shared memory only; does not start the SDK.\n"
                     "Restart this viewer after restarting the driver.\n";
        return 0;
      }
      if (arg == "--headless") {
        headless = true;
      } else if (arg == "--config" && i + 1 < argc) {
        config_path = argv[++i];
      } else if (arg == "--screenshot" && i + 1 < argc) {
        screenshot = argv[++i];
      } else if (arg == "--duration" && i + 1 < argc) {
        std::size_t used = 0;
        const std::string value(argv[++i]);
        duration = std::stod(value, &used);
        if (used != value.size() || !std::isfinite(duration) || duration <= 0) {
          throw std::invalid_argument("duration must be positive seconds");
        }
      } else {
        throw std::invalid_argument("unknown option or missing value: " + arg);
      }
    }
    if (headless && !screenshot.empty()) {
      throw std::invalid_argument("--screenshot requires the visual window");
    }
#ifndef PURE_NAV_DRIVER_UI_VISUAL
    if (!headless) {
      throw std::runtime_error(
          "Pangolin not built; use --headless or rebuild "
          "with -DPURE_NAV_UI_VISUAL=ON");
    }
#endif
    const auto config = pure::driver::loadLivoxConfig(config_path);
    ui::DriverMonitor monitor(config);
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    std::cout << "Reading " << config.shm_name
              << " capacity=" << config.shm_capacity
              << "; point coordinates are in the lidar frame (m).\n";
    Consumer consumer(monitor);
    if (headless) {
      const auto start = ui::Clock::now();
      auto next_report = start;
      while (!interrupted && !consumer.stopped() && !expired(start, duration)) {
        if (ui::Clock::now() >= next_report) {
          report(monitor.snapshot());
          next_report = ui::Clock::now() + std::chrono::seconds(1);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
    }
#ifdef PURE_NAV_DRIVER_UI_VISUAL
    else {
      runVisual(monitor, consumer, duration, screenshot);
    }
#endif
    consumer.check();
    const auto final = monitor.snapshot();
    report(final);
    if (duration > 0 && !interrupted
        && ((config.enable_point_cloud && final.packets == 0)
            || (config.enable_imu && final.samples == 0))) {
      std::cerr
          << "No valid shared-memory data for one or more enabled channels.\n";
      return 1;
    }
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "driver UI: " << e.what() << '\n';
    return 1;
  }
}
