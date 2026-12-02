#include <algorithm>
#include <atomic>
#include <cmath>
#include <csignal>
#include <exception>
#include <functional>
#include <iomanip>
#include <iostream>
#include <set>
#include <sstream>
#include <thread>

#include "camera_monitor.hpp"
#include "config/yaml.hpp"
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
    explicit Consumer(std::function<void()> poll)
        : thread_([this, poll = std::move(poll)] {
            try {
              while (!stop_.load()) {
                poll();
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
  void runVisual(ui::DriverMonitor* monitor, ui::CameraMonitor* camera_monitor,
                 const Consumer& consumer, double duration,
                 const std::string& screenshot) {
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
    pangolin::Var<std::string> cloud_status("ui.Livox Cloud IMU", "WAITING");
    pangolin::Var<std::string> messages("ui.Livox msg packets IMU", "0");
    pangolin::Var<std::string> rates("ui.Packets IMU per sec", "0, 0");
    pangolin::Var<std::string> frames("ui.Frames points", "0, 0");
    pangolin::Var<std::string> missed("ui.SHM overwritten", "0");
    pangolin::Var<std::string> invalid("ui.Invalid rewinds", "0, 0");
    pangolin::Var<std::string> acceleration("ui.Acc m_s2 XYZ", "0, 0, 0");
    pangolin::Var<std::string> gyro("ui.Gyro rad_s XYZ", "0, 0, 0");
    pangolin::Var<std::string> gravity("ui.Acc magnitude m_s2", "0");
    pangolin::Var<std::string> stamps("ui.Point stamp ns", "0");
    pangolin::Var<std::string> imu_stamp("ui.IMU stamp ns", "0");
    pangolin::Var<std::string> error("ui.Connection error", "");

    pangolin::Var<std::string> camera_status("ui.Hik image", "DISABLED");
    pangolin::Var<std::string> camera_frames("ui.Hik frames FPS", "0, 0");
    pangolin::Var<std::string> camera_size("ui.Hik size RGB8", "0 x 0");
    pangolin::Var<std::string> camera_stamp("ui.Hik frame timestamp_ns", "0");
    pangolin::Var<std::string> camera_missed("ui.Hik skipped invalid", "0, 0");
    pangolin::Var<std::string> camera_error("ui.Hik error", "");
    auto& image_view = pangolin::CreateDisplay().SetBounds(
        monitor ? .34 : 0, 1,
        monitor ? pangolin::Attach(.62) : pangolin::Attach::Pix(340), 1);
    image_view.Show(camera_monitor != nullptr);
    std::unique_ptr<pangolin::GlTexture> texture;
    uint64_t uploaded = 0;
    int texture_width = 0, texture_height = 0;

    const auto home = pangolin::ModelViewLookAt(8, -12, 10, 0, 0, 0,
                                                pangolin::AxisZ);
    pangolin::OpenGlRenderState camera(
        pangolin::ProjectionMatrix(1100, 600, 650, 650, 550, 300, .05, 300),
        home);
    auto& view = pangolin::CreateDisplay()
                     .SetBounds(.34, 1, pangolin::Attach::Pix(340),
                                camera_monitor ? .62 : 1)
                     .SetHandler(new pangolin::Handler3D(camera));
    view.Show(monitor != nullptr);
    pangolin::DataLog acc_log, gyro_log;
    acc_log.SetLabels({"Acc X (m/s^2)", "Acc Y (m/s^2)", "Acc Z (m/s^2)"});
    gyro_log.SetLabels({"Gyro X (rad/s)", "Gyro Y (rad/s)", "Gyro Z (rad/s)"});
    pangolin::Plotter acc_plot(&acc_log, 0, 1000, -15, 15, 200, 5);
    pangolin::Plotter gyro_plot(&gyro_log, 0, 1000, -2, 2, 200, .5);
    acc_plot.SetBounds(.17, .34, pangolin::Attach::Pix(340), 1);
    gyro_plot.SetBounds(0, .17, pangolin::Attach::Pix(340), 1);
    acc_plot.Show(monitor != nullptr);
    gyro_plot.Show(monitor != nullptr);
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
        const auto state = monitor ? monitor->snapshot()
                                   : ui::MonitorSnapshot{};
        cloud_status = monitor ? channelStatus(state.last_point) + ", "
                                     + channelStatus(state.last_imu)
                               : "DISABLED";
        messages = std::to_string(state.messages) + ", "
                 + std::to_string(state.packets) + ", "
                 + std::to_string(state.samples);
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
        error = state.error;
        if (camera_monitor) {
          const auto cs = camera_monitor->snapshot();
          camera_status = channelStatus(cs.received);
          camera_frames = std::to_string(cs.frames) + ", "
                        + std::to_string(age(cs.received) < 1 ? cs.fps : 0);
          camera_missed = std::to_string(cs.missed) + ", "
                        + std::to_string(cs.invalid);
          camera_error = cs.error;
          if (cs.image) {
            const auto& info = cs.image->info;
            camera_size = std::to_string(info.width) + " x "
                        + std::to_string(info.height);
            camera_stamp = std::to_string(info.frame_number) + ", "
                         + std::to_string(info.timestamp_ns);
            if (!pause.Get() && uploaded != cs.image->sequence) {
              GLint limit = 0;
              glGetIntegerv(GL_MAX_TEXTURE_SIZE, &limit);
              if (info.width > static_cast<unsigned>(limit)
                  || info.height > static_cast<unsigned>(limit)) {
                camera_error = "Image exceeds GL_MAX_TEXTURE_SIZE";
              } else {
                if (!texture || texture_width != static_cast<int>(info.width)
                    || texture_height != static_cast<int>(info.height)) {
                  texture = std::make_unique<pangolin::GlTexture>(
                      info.width, info.height, GL_RGB8, false, 0, GL_RGB,
                      GL_UNSIGNED_BYTE);
                  texture_width = info.width;
                  texture_height = info.height;
                  image_view.SetAspect(static_cast<double>(info.width)
                                       / info.height);
                }
                // RGB 行可能不是 4 字节对齐（例如宽度 641），禁止默认行填充。
                glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
                texture->Upload(cs.image->pixels.data(), GL_RGB,
                                GL_UNSIGNED_BYTE);
                uploaded = cs.image->sequence;
              }
            }
          }
        }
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
      if (monitor) {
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
      }
      if (camera_monitor && texture) {
        image_view.Activate();
        glColor3f(1, 1, 1);
        texture->RenderToViewportFlipY();
      }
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
    std::filesystem::path config_path, camera_path;
    std::filesystem::path driver_path = PURE_NAV_DRIVER_SELECTION;
    bool headless = false;
    double duration = 0;
    std::string screenshot, modules;
    for (int i = 1; i < argc; ++i) {
      const std::string arg(argv[i]);
      if (arg == "--help") {
        std::cout << "Usage: test_driver_ui [--modules livox,hik] "
                     "[--driver-config driver.yaml]\n"
                     "  [--config livox.yaml] [--camera-config hik.yaml] "
                     "[--headless]\n"
                     "  [--duration SECONDS] [--screenshot FILE.png]\n"
                     "Default modules follow config/driver.yaml (serial has no "
                     "view).\n"
                     "Reads shared memory only; does not start camera or lidar "
                     "SDKs.\n"
                     "Restart this viewer after restarting the driver.\n";
        return 0;
      }
      if (arg == "--headless") {
        headless = true;
      } else if (arg == "--config" && i + 1 < argc) {
        config_path = argv[++i];
      } else if (arg == "--camera-config" && i + 1 < argc) {
        camera_path = argv[++i];
      } else if (arg == "--driver-config" && i + 1 < argc) {
        driver_path = argv[++i];
      } else if (arg == "--modules" && i + 1 < argc) {
        modules = argv[++i];
        if (modules.empty()) {
          throw std::invalid_argument("empty --modules");
        }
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
    std::set<std::string> selected;
    auto select = [&](const std::string& name) {
      if ((name != "livox" && name != "hik" && name != "serial")
          || !selected.insert(name).second) {
        throw std::invalid_argument("unknown or duplicate module: " + name);
      }
    };
    if (modules.empty()) {
      const auto root = pure::common::config::load(driver_path);
      const auto list = root["modules"];
      if (!list.IsSequence()) {
        throw std::invalid_argument("driver modules must be a sequence");
      }
      for (const auto& item : list) {
        select(item.as<std::string>());
      }
    } else {
      if (modules.back() == ',') {
        throw std::invalid_argument("empty module");
      }
      std::istringstream stream(modules);
      std::string name;
      while (std::getline(stream, name, ',')) {
        select(name);
      }
    }
    if (!selected.count("livox") && !selected.count("hik")) {
      throw std::invalid_argument("select livox and/or hik for this UI");
    }
    if (headless && !screenshot.empty()) {
      throw std::invalid_argument("--screenshot requires the visual window");
    }
#ifndef PURE_NAV_DRIVER_UI_VISUAL
    if (!headless) {
      throw std::runtime_error(
          "Pangolin not built; use --headless or rebuild with "
          "-DPURE_NAV_UI_VISUAL=ON");
    }
#endif
    pure::driver::LivoxConfig config;
    std::unique_ptr<ui::DriverMonitor> monitor;
    std::unique_ptr<ui::CameraMonitor> camera_monitor;
    if (selected.count("livox")) {
      config = pure::driver::loadLivoxConfig(
          config_path.empty() ? pure::driver::defaultLivoxConfigPath()
                              : config_path);
      monitor = std::make_unique<ui::DriverMonitor>(config);
      std::cout << "Reading Livox " << config.shm_name
                << " capacity=" << config.shm_capacity << '\n';
    }
    if (selected.count("hik")) {
      const auto camera_config = pure::driver::loadHikConfig(
          camera_path.empty() ? pure::driver::defaultHikConfigPath()
                              : camera_path);
      camera_monitor = std::make_unique<ui::CameraMonitor>(camera_config);
      std::cout << "Reading Hik " << camera_config.shm_name
                << " max_frame_bytes=" << camera_config.max_frame_bytes << '\n';
    }
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    Consumer consumer([&] {
      if (monitor) {
        monitor->poll();
      }
      if (camera_monitor) {
        camera_monitor->poll();
      }
    });
    auto reportAll = [&] {
      if (monitor) {
        report(monitor->snapshot());
      }
      if (camera_monitor) {
        const auto cs = camera_monitor->snapshot();
        std::cout << "hik_shm=" << (cs.attached ? "attached" : "waiting")
                  << " images=" << cs.frames << " skipped=" << cs.missed
                  << " invalid=" << cs.invalid
                  << " status=" << channelStatus(cs.received)
                  << " fps=" << (age(cs.received) < 1 ? cs.fps : 0);
        if (cs.image) {
          const auto& info = cs.image->info;
          std::cout << " RGB8=" << info.width << 'x' << info.height
                    << " bytes=" << info.data_size
                    << " sequence=" << cs.image->sequence
                    << " frame=" << info.frame_number
                    << " timestamp_ns=" << info.timestamp_ns;
        }
        if (!cs.error.empty()) {
          std::cout << " error=" << cs.error;
        }
        std::cout << std::endl;
      }
    };
    if (headless) {
      const auto start = ui::Clock::now();
      auto next_report = start;
      while (!interrupted && !consumer.stopped() && !expired(start, duration)) {
        if (ui::Clock::now() >= next_report) {
          reportAll();
          next_report = ui::Clock::now() + std::chrono::seconds(1);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
    }
#ifdef PURE_NAV_DRIVER_UI_VISUAL
    else {
      runVisual(monitor.get(), camera_monitor.get(), consumer, duration,
                screenshot);
    }
#endif
    consumer.check();
    reportAll();
    const auto final = monitor ? monitor->snapshot() : ui::MonitorSnapshot{};
    const bool missing_livox =
        monitor
        && ((config.enable_point_cloud && final.packets == 0)
            || (config.enable_imu && final.samples == 0));
    const bool missing_camera = camera_monitor
                             && camera_monitor->snapshot().frames == 0;
    if (duration > 0 && !interrupted && (missing_livox || missing_camera)) {
      std::cerr
          << "No valid shared-memory data for one or more selected channels.\n";
      return 1;
    }
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "driver UI: " << e.what() << '\n';
    return 1;
  }
}
