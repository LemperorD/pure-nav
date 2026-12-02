#include "visual/viewer.hpp"

#include <pangolin/pangolin.h>
#include <yaml-cpp/yaml.h>

#include <chrono>
#include <cmath>
#include <csignal>
#include <fstream>
#include <thread>

#include "data/type_alias.hpp"

namespace pure::ui {
  namespace {
    volatile std::sig_atomic_t stopping = 0;
    void onSignal(int) {
      stopping = 1;
    }

    bool point(const YAML::Node& p) {
      if (!p.IsSequence() || p.size() != 3) {
        return false;
      }
      for (const auto& v : p) {
        if (!v.IsScalar() || !std::isfinite(v.as<double>())) {
          return false;
        }
      }
      return true;
    }

    void vertex(const YAML::Node& p) {
      glVertex3d(p[0].as<double>(), p[1].as<double>(), p[2].as<double>());
    }

    bool validRoute(const YAML::Node& route, const YAML::Node& state) {
      return state["status"].as<int>() == 1 && route["status"].as<int>() == 1
          && route["frame"].as<int>() == state["frame"].as<int>()
          && route["stamp_ns"].as<long long>()
                 <= state["stamp_ns"].as<long long>()
          && route["valid_until_ns"].as<long long>()
                 >= state["stamp_ns"].as<long long>();
    }

    void drawRoute(const YAML::Node& route, float r, float g, float b) {
      glColor3f(r, g, b);
      glLineWidth(3);
      glBegin(GL_LINE_STRIP);
      for (const auto& p : route["points"]) {
        if (point(p)) {
          vertex(p);
        }
      }
      glEnd();
    }
  }  // namespace

  bool viewerInterrupted() noexcept { return stopping != 0; }

  int runViewer(const std::filesystem::path& snapshot,
                const std::function<bool()>& stop_requested) {
    stopping = 0;
    const auto old_int = std::signal(SIGINT, onSignal);
    const auto old_term = std::signal(SIGTERM, onSignal);
    pangolin::CreateWindowAndBind("Pure Nav | Navigation Debug", 1280, 800);
    // 在动态库卸载前释放字体纹理与窗口，避免静态析构期间访问已卸载的 GL 驱动。
    struct WindowCleanup {
      ~WindowCleanup() {
        pangolin::DestroyWindow("Pure Nav | Navigation Debug");
      }
    } window_cleanup;
    glEnable(GL_DEPTH_TEST);
    pangolin::CreatePanel("ui").SetBounds(0, 1, 0, pangolin::Attach::Pix(220));
    pangolin::Var<bool> show_map("ui.Map", true, true);
    pangolin::Var<bool> show_global("ui.Global route", true, true);
    pangolin::Var<bool> show_local("ui.Local trajectory", true, true);
    pangolin::Var<bool> follow("ui.Follow", false, true);
    pangolin::Var<bool> pause("ui.Pause display", false, true);
    pangolin::Var<bool> reset("ui.Reset camera", false, false);
    pangolin::Var<std::string> status("ui.Data", "Waiting for snapshot");
    pangolin::Var<std::string> localization("ui.Localization", "unknown");
    pangolin::Var<std::string> frame("ui.Frame", "unknown");
    const auto home = pangolin::ModelViewLookAt(12, -15, 18, 0, 0, 0,
                                                pangolin::AxisZ);
    pangolin::OpenGlRenderState camera(
        pangolin::ProjectionMatrix(1280, 800, 700, 700, 640, 400, .1, 2000),
        home);
    auto& view = pangolin::CreateDisplay()
                     .SetBounds(0, 1, pangolin::Attach::Pix(220), 1)
                     .SetHandler(new pangolin::Handler3D(camera));
    YAML::Node data;
    auto next = std::chrono::steady_clock::now();
    while (!pangolin::ShouldQuit() && !stopping
           && !(stop_requested && stop_requested())) {
      const auto now = std::chrono::steady_clock::now();
      if (!pause.Get() && now >= next) {
        next = now + std::chrono::milliseconds(200);
        try {
          // 与 Web 服务采用相同的体积上限，读入完成后才替换当前帧。
          std::ifstream file(snapshot, std::ios::binary | std::ios::ate);
          if (!file || file.tellg() > 8 * 1024 * 1024) {
            throw std::runtime_error("snapshot unavailable");
          }
          file.seekg(0);
          auto candidate = YAML::Load(file);
          if (candidate["version"].as<int>() != 1
              || !point(candidate["state"]["position"])) {
            throw std::runtime_error("invalid snapshot");
          }
          const auto state_node = candidate["state"];
          state_node["status"].as<unsigned>();
          state_node["frame"].as<int>();
          state_node["stamp_ns"].as<long long>();
          candidate["published_ms"].as<long long>();
          candidate["state_age_ms"].as<double>();
          const auto orientation = state_node["orientation"];
          if (!orientation.IsSequence() || orientation.size() != 4) {
            throw std::runtime_error("invalid orientation");
          }
          double norm = 0;
          for (const auto& v : orientation) {
            const auto value = v.as<double>();
            norm += value * value;
          }
          if (!std::isfinite(norm) || norm < 1e-12) {
            throw std::runtime_error("invalid orientation norm");
          }
          for (const auto* name : {"map", "global_route", "trajectory"}) {
            const auto layer = candidate[name];
            layer["frame"].as<int>();
            if (!layer["points"].IsSequence()) {
              throw std::runtime_error("invalid points");
            }
            for (const auto& p : layer["points"]) {
              if (!point(p)) {
                throw std::runtime_error("invalid point");
              }
            }
            if (std::string(name) != "map") {
              layer["status"].as<int>();
              layer["stamp_ns"].as<long long>();
              layer["valid_until_ns"].as<long long>();
            }
          }
          data = candidate;
          const auto wall_ms =
              std::chrono::duration_cast<std::chrono::milliseconds>(
                  std::chrono::system_clock::now().time_since_epoch())
                  .count();
          const auto age = wall_ms - data["published_ms"].as<long long>();
          status = (age > 3000
                    || data["state_age_ms"].as<double>() + age > 3000)
                     ? "Stale"
                     : "Live";
          const char* names[] = {"Initializing", "Tracking", "Degraded",
                                 "Lost"};
          const auto state = data["state"]["status"].as<unsigned>();
          localization = state < 4 ? names[state] : "Unknown";
          frame = data["state"]["frame"].as<std::string>();
        } catch (const std::exception&) {
          status = "Snapshot unavailable";
        }
      }
      if (pangolin::Pushed(reset)) {
        camera.SetModelViewMatrix(home);
      }
      if (pause.Get()) {
        status = "Display paused";
      }
      glClearColor(.035f, .055f, .09f, 1);
      glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
      if (data && follow.Get()) {
        const auto p = data["state"]["position"];
        const double x = p[0].as<double>(), y = p[1].as<double>(),
                     z = p[2].as<double>();
        camera.SetModelViewMatrix(pangolin::ModelViewLookAt(
            x + 12, y - 15, z + 18, x, y, z, pangolin::AxisZ));
      }
      view.Activate(camera);
      pangolin::glDrawAxis(2);
      if (data) {
        const auto state = data["state"];
        if (show_map.Get()
            && data["map"]["frame"].as<int>() == state["frame"].as<int>()) {
          glColor3f(.35f, .55f, .75f);
          glPointSize(2);
          glBegin(GL_POINTS);
          for (const auto& p : data["map"]["points"]) {
            if (point(p)) {
              vertex(p);
            }
          }
          glEnd();
        }
        if (show_global.Get() && validRoute(data["global_route"], state)) {
          drawRoute(data["global_route"], .95f, .7f, .3f);
        }
        if (show_local.Get() && validRoute(data["trajectory"], state)) {
          drawRoute(data["trajectory"], .25f, .9f, .75f);
        }
        const auto q = state["orientation"];
        glPushMatrix();
        const auto p = state["position"];
        Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
        transform.block<3, 1>(0, 3) = core::Vec3d(
            p[0].as<double>(), p[1].as<double>(), p[2].as<double>());
        const core::Quaterniond orientation(
            q[3].as<double>(), q[0].as<double>(), q[1].as<double>(),
            q[2].as<double>());
        transform.block<3, 3>(0,
                              0) = orientation.normalized().toRotationMatrix();
        glMultMatrixd(transform.data());
        pangolin::glDrawAxis(.8);
        glPopMatrix();
      }
      pangolin::FinishFrame();
      std::this_thread::sleep_for(std::chrono::milliseconds(16));
    }
    std::signal(SIGINT, old_int);
    std::signal(SIGTERM, old_term);
    return 0;
  }
}  // namespace pure::ui
