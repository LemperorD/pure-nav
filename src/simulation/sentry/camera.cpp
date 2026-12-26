#include "camera.hpp"

#include <EGL/egl.h>
#include <EGL/eglext.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace pure::simulation::sentry {
  struct Camera::Impl {
    Course& scene;
    EGLDisplay display{EGL_NO_DISPLAY};
    EGLSurface surface{EGL_NO_SURFACE};
    EGLContext context{EGL_NO_CONTEXT};
    mjvScene view{};
    mjrContext renderer{};
    mjvOption options{};
    mjvCamera camera{};
    double last_time{}, side_angle{};
    explicit Impl(Course& source) : scene(source) {
      mjv_defaultScene(&view);
      mjr_defaultContext(&renderer);
      mjv_defaultOption(&options);
      mjv_defaultCamera(&camera);
    }
    void init() {
      // 有桌面时优先使用默认显卡，离屏测试允许 Mesa surfaceless。
      display = eglGetDisplay(EGL_DEFAULT_DISPLAY);
      if (!eglInitialize(display, nullptr, nullptr)) {
        display = eglGetPlatformDisplay(EGL_PLATFORM_SURFACELESS_MESA, nullptr,
                                        nullptr);
        if (!eglInitialize(display, nullptr, nullptr)) {
          throw std::runtime_error("EGL display unavailable");
        }
      }
      const EGLint attrs[] = {EGL_SURFACE_TYPE,
                              EGL_PBUFFER_BIT,
                              EGL_RENDERABLE_TYPE,
                              EGL_OPENGL_BIT,
                              EGL_RED_SIZE,
                              8,
                              EGL_GREEN_SIZE,
                              8,
                              EGL_BLUE_SIZE,
                              8,
                              EGL_NONE};
      EGLConfig config{};
      EGLint count = 0;
      if (!eglBindAPI(EGL_OPENGL_API)
          || !eglChooseConfig(display, attrs, &config, 1, &count) || !count) {
        throw std::runtime_error("EGL OpenGL config unavailable");
      }
      const EGLint size[] = {EGL_WIDTH, 1, EGL_HEIGHT, 1, EGL_NONE};
      surface = eglCreatePbufferSurface(display, config, size);
      context = eglCreateContext(display, config, EGL_NO_CONTEXT, nullptr);
      if (!surface || !context
          || !eglMakeCurrent(display, surface, surface, context)) {
        throw std::runtime_error("EGL context unavailable");
      }
      mjv_makeScene(scene.model(), &view, 1000);
      mjr_makeContext(scene.model(), &renderer, mjFONTSCALE_100);
      mjr_setBuffer(mjFB_OFFSCREEN, &renderer);
      if (renderer.currentBuffer != mjFB_OFFSCREEN) {
        throw std::runtime_error("MuJoCo framebuffer unavailable");
      }
      options.geomgroup[3] = options.geomgroup[4] = 1;
      options.geomgroup[5] = 0;
    }
    ~Impl() {
      mjr_freeContext(&renderer);
      mjv_freeScene(&view);
      if (display) {
        eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        if (context) {
          eglDestroyContext(display, context);
        }
        if (surface) {
          eglDestroySurface(display, surface);
        }
        eglTerminate(display);
      }
    }
  };
  Camera::Camera(Course& scene) : impl_(std::make_unique<Impl>(scene)) {
    impl_->init();
    follow();
  }
  Camera::~Camera() = default;
  void Camera::follow() {
    impl_->last_time = impl_->scene.data()->time;
    impl_->side_angle = 0;
    automatic = true;
    overhead = false;
    distance = 3.8;
    elevation = -39;
    azimuth = 72;
  }
  void Camera::advance() {
    auto& ctx = *impl_;
    auto& sim = ctx.scene;
    const auto v = sim.velocity();
    double dt = std::clamp(sim.data()->time - ctx.last_time, 0., .2);
    ctx.last_time = sim.data()->time;
    // 跟踪平移速度，折叠时平滑转向侧面，能同时看到关节和横梁。
    const double target = automatic && sim.phase != Phase::kSpin ? 58. : 0.;
    ctx.side_angle += std::clamp(target - ctx.side_angle, -52 * dt, 52 * dt);
    if (automatic && v.norm() > .3 && sim.phase != Phase::kBraking) {
      double angle = std::atan2(v.y(), v.x()) * 180 / std::acos(-1.);
      azimuth += std::clamp(std::remainder(angle - azimuth, 360.) * dt * 3.5,
                            -95 * dt, 95 * dt);
    }
  }
  QImage Camera::image() {
    auto& ctx = *impl_;
    auto& cam = ctx.camera;
    auto& sim = ctx.scene;
    const auto p = sim.position();
    cam.azimuth = overhead ? 90. : azimuth + ctx.side_angle;
    cam.elevation = overhead ? -89.9 : elevation;
    cam.distance = overhead ? 33. : distance;
    cam.lookat[0] = overhead ? 0 : p.x();
    cam.lookat[1] = overhead ? 0 : p.y();
    cam.lookat[2] = overhead ? 0 : sim.data()->qpos[2] + .09;
    mjv_updateScene(sim.model(), sim.data(), &ctx.options, nullptr, &cam,
                    mjCAT_ALL, &ctx.view);
    const mjrRect viewport{0, 0, 768, 720};
    mjr_render(viewport, &ctx.view, &ctx.renderer);
    QImage frame(viewport.width, viewport.height, QImage::Format_RGB888);
    mjr_readPixels(frame.bits(), nullptr, viewport, &ctx.renderer);
    return frame.mirrored();
  }
}  // namespace pure::simulation::sentry
