#include "visual/gl_viewport.hpp"

#include <GL/gl.h>

#include <QMouseEvent>
#include <QWheelEvent>
#include <algorithm>
#include <cmath>
#include <limits>

namespace pure::ui {
  namespace {
    constexpr double kPi = 3.14159265358979323846;

    std::array<float, 3> turboColor(double t) {
      t = std::clamp(t, 0.0, 1.0);
      const std::array<std::array<float, 3>, 5> stops = {
          {
           {0.18F, 0.45F, 0.92F},
           {0.10F, 0.80F, 0.78F},
           {0.48F, 0.90F, 0.38F},
           {0.98F, 0.76F, 0.22F},
           {0.95F, 0.32F, 0.30F},
           }
      };
      const double scaled = t * 4.0;
      const int idx = std::min(3, static_cast<int>(scaled));
      const float frac = static_cast<float>(scaled - idx);
      return {
          stops[idx][0] + (stops[idx + 1][0] - stops[idx][0]) * frac,
          stops[idx][1] + (stops[idx + 1][1] - stops[idx][1]) * frac,
          stops[idx][2] + (stops[idx + 1][2] - stops[idx][2]) * frac,
      };
    }

    Eigen::Matrix4d perspectiveMatrix(double fov_rad, double aspect,
                                      double near_z, double far_z) {
      Eigen::Matrix4d m = Eigen::Matrix4d::Zero();
      const double f = 1.0 / std::tan(fov_rad * 0.5);
      m(0, 0) = f / std::max(aspect, 1e-4);
      m(1, 1) = f;
      m(2, 2) = (far_z + near_z) / (near_z - far_z);
      m(2, 3) = (2.0 * far_z * near_z) / (near_z - far_z);
      m(3, 2) = -1.0;
      return m;
    }

    Eigen::Matrix4d orthoMatrix(double left, double right, double bottom,
                                double top, double near_z, double far_z) {
      Eigen::Matrix4d m = Eigen::Matrix4d::Identity();
      m(0, 0) = 2.0 / (right - left);
      m(1, 1) = 2.0 / (top - bottom);
      m(2, 2) = -2.0 / (far_z - near_z);
      m(0, 3) = -(right + left) / (right - left);
      m(1, 3) = -(top + bottom) / (top - bottom);
      m(2, 3) = -(far_z + near_z) / (far_z - near_z);
      return m;
    }

    Eigen::Matrix4d lookAtMatrix(const core::Vec3d& eye,
                                 const core::Vec3d& center,
                                 const core::Vec3d& up) {
      const core::Vec3d f = (center - eye).normalized();
      core::Vec3d s = f.cross(up);
      if (s.norm() < 1e-6) {
        s = core::Vec3d(1.0, 0.0, 0.0);
      } else {
        s.normalize();
      }
      const core::Vec3d u = s.cross(f);
      Eigen::Matrix4d m = Eigen::Matrix4d::Identity();
      m.block<1, 3>(0, 0) = s.transpose();
      m.block<1, 3>(1, 0) = u.transpose();
      m.block<1, 3>(2, 0) = -f.transpose();
      m(0, 3) = -s.dot(eye);
      m(1, 3) = -u.dot(eye);
      m(2, 3) = f.dot(eye);
      return m;
    }

    void drawAxisTriad(const core::Vec3d& origin, const core::Quaterniond& q,
                       double len, float width) {
      const Eigen::Matrix3d rot = q.normalized().toRotationMatrix();
      glLineWidth(width);
      glBegin(GL_LINES);
      glColor3f(0.95F, 0.30F, 0.32F);
      glVertex3dv(origin.data());
      const core::Vec3d ax = origin + rot.col(0) * len;
      glVertex3dv(ax.data());
      glColor3f(0.22F, 0.85F, 0.48F);
      glVertex3dv(origin.data());
      const core::Vec3d ay = origin + rot.col(1) * len;
      glVertex3dv(ay.data());
      glColor3f(0.30F, 0.60F, 0.98F);
      glVertex3dv(origin.data());
      const core::Vec3d az = origin + rot.col(2) * len;
      glVertex3dv(az.data());
      glEnd();
    }
  }  // namespace

  GlViewport::GlViewport(QWidget* parent) : QOpenGLWidget(parent) {
    setMouseTracking(true);
    setFocusPolicy(Qt::StrongFocus);
  }

  void GlViewport::setFrame(const ViewerFrame& frame) {
    const std::string identity = frame.session + "/"
                               + std::to_string(frame.state_frame);
    if (frame.valid && identity != last_identity_) {
      trail_.clear();
      measure_pts_.clear();
      last_identity_ = identity;
      last_sequence_.clear();
      has_fit_ = false;
    }
    frame_ = frame;
    // 预构建连续 float 顶点/颜色缓冲，paintGL 用 glDrawArrays
    // 批量提交，避免十万次立即模式调用。
    map_xyz_.clear();
    map_rgba_.clear();
    map_xyz_.reserve(frame_.map_points.size() * 3);
    map_rgba_.reserve(frame_.map_points.size() * 4);
    for (const auto& p : frame_.map_points) {
      map_xyz_.push_back(static_cast<float>(p.x()));
      map_xyz_.push_back(static_cast<float>(p.y()));
      map_xyz_.push_back(static_cast<float>(p.z()));
      const auto c = turboColor(p.z() * 0.32 + 0.22);
      map_rgba_.push_back(c[0]);
      map_rgba_.push_back(c[1]);
      map_rgba_.push_back(c[2]);
      map_rgba_.push_back(0.85F);
    }
    scan_xyz_.clear();
    scan_xyz_.reserve(frame_.scan_points.size() * 3);
    for (const auto& p : frame_.scan_points) {
      scan_xyz_.push_back(static_cast<float>(p.x()));
      scan_xyz_.push_back(static_cast<float>(p.y()));
      scan_xyz_.push_back(static_cast<float>(p.z()));
    }
    mdetector_xyz_.clear();
    mdetector_xyz_.reserve(frame_.m_detector_points.size() * 3);
    for (const auto& p : frame_.m_detector_points) {
      mdetector_xyz_.push_back(static_cast<float>(p.x()));
      mdetector_xyz_.push_back(static_cast<float>(p.y()));
      mdetector_xyz_.push_back(static_cast<float>(p.z()));
    }
    if (frame_.valid && frame_.state_status == 1
        && frame_.sequence != last_sequence_) {
      trail_.push_back(frame_.position);
      if (trail_.size() > 5000) {
        trail_.erase(trail_.begin());
      }
      last_sequence_ = frame_.sequence;
    }
    if (frame_.valid && !has_fit_
        && (!frame_.map_points.empty() || !frame_.scan_points.empty())) {
      fitMap();
    }
    update();
  }

  void GlViewport::setLayers(const ViewerLayers& layers) {
    layers_ = layers;
    update();
  }

  void GlViewport::setToolMode(ToolMode mode) {
    tool_ = mode;
    dragging_goal_ = false;
    setCursor(mode == ToolMode::kInteract ? Qt::OpenHandCursor
                                          : Qt::CrossCursor);
    update();
  }

  void GlViewport::setTopDown(bool top_down) {
    top_down_ = top_down;
    update();
  }

  void GlViewport::setFollowRobot(bool follow) {
    follow_ = follow;
    update();
  }

  void GlViewport::resetCamera() {
    azimuth_ = -0.65;
    elevation_ = 0.75;
    distance_ = 14.0;
    if (frame_.valid) {
      target_ = frame_.position;
    } else {
      target_ = core::Vec3d::Zero();
    }
    update();
  }

  void GlViewport::fitMap() {
    std::vector<core::Vec3d> pts;
    pts.reserve(frame_.map_points.size() + frame_.scan_points.size() + 1);
    for (const auto& p : frame_.map_points) {
      pts.push_back(p);
    }
    for (const auto& p : frame_.scan_points) {
      pts.push_back(p);
    }
    if (frame_.valid) {
      pts.push_back(frame_.position);
    }
    if (pts.empty()) {
      return;
    }
    core::Vec3d lo = pts.front(), hi = pts.front();
    for (const auto& p : pts) {
      lo = lo.cwiseMin(p);
      hi = hi.cwiseMax(p);
    }
    target_ = 0.5 * (lo + hi);
    const double span = std::max(2.0, (hi - lo).head<2>().norm());
    distance_ = std::clamp(span * 1.15, 3.0, 120.0);
    has_fit_ = true;
    update();
  }

  void GlViewport::clearMeasure() {
    measure_pts_.clear();
    emit measureUpdated("测距已清除");
    update();
  }

  void GlViewport::initializeGL() {
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glEnable(GL_POINT_SMOOTH);
    glEnable(GL_LINE_SMOOTH);
    glHint(GL_LINE_SMOOTH_HINT, GL_NICEST);
  }

  void GlViewport::resizeGL(int w, int h) {
    glViewport(0, 0, std::max(1, w), std::max(1, h));
  }

  void GlViewport::computeMatrices(Eigen::Matrix4d& proj,
                                   Eigen::Matrix4d& view) const {
    const double aspect = static_cast<double>(std::max(1, width()))
                        / std::max(1, height());
    const core::Vec3d focus = (follow_ && frame_.valid) ? frame_.position
                                                        : target_;
    if (top_down_) {
      const double half_h = std::max(1.0, distance_ * 0.45);
      const double half_w = half_h * aspect;
      proj = orthoMatrix(-half_w, half_w, -half_h, half_h, 0.1, 600.0);
      view = lookAtMatrix(focus + core::Vec3d(0.0, 0.0, 150.0), focus,
                          core::Vec3d(0.0, 1.0, 0.0));
    } else {
      const double cos_el = std::cos(elevation_);
      const core::Vec3d eye(focus.x() + distance_ * cos_el * std::sin(azimuth_),
                            focus.y() - distance_ * cos_el * std::cos(azimuth_),
                            focus.z() + distance_ * std::sin(elevation_));
      proj = perspectiveMatrix(48.0 * kPi / 180.0, aspect, 0.05, 600.0);
      view = lookAtMatrix(eye, focus, core::Vec3d(0.0, 0.0, 1.0));
    }
  }

  bool GlViewport::unprojectToGround(const QPoint& pos, double ground_z,
                                     core::Vec3d& out) const {
    if (width() <= 0 || height() <= 0) {
      return false;
    }
    Eigen::Matrix4d proj, view;
    computeMatrices(proj, view);
    const Eigen::Matrix4d mvp = proj * view;
    if (std::abs(mvp.determinant()) < 1e-12) {
      return false;
    }
    const Eigen::Matrix4d inv = mvp.inverse();
    const double nx = (2.0 * pos.x() / width()) - 1.0;
    const double ny = 1.0 - (2.0 * pos.y() / height());
    const Eigen::Vector4d p0_h = inv * Eigen::Vector4d(nx, ny, -1.0, 1.0);
    const Eigen::Vector4d p1_h = inv * Eigen::Vector4d(nx, ny, 1.0, 1.0);
    if (std::abs(p0_h.w()) < 1e-7 || std::abs(p1_h.w()) < 1e-7) {
      return false;
    }
    const core::Vec3d p0 = p0_h.head<3>() / p0_h.w();
    const core::Vec3d p1 = p1_h.head<3>() / p1_h.w();
    const double dz = p1.z() - p0.z();
    if (std::abs(dz) < 1e-7) {
      out = {p0.x(), p0.y(), ground_z};
      return true;
    }
    const double t = (ground_z - p0.z()) / dz;
    if (!top_down_ && t < 0.0) {
      return false;
    }
    out = p0 + t * (p1 - p0);
    out.z() = ground_z;
    return out.allFinite();
  }

  void GlViewport::paintGL() {
    glClearColor(0.055F, 0.070F, 0.095F, 1.0F);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    Eigen::Matrix4d proj, view;
    computeMatrices(proj, view);
    glMatrixMode(GL_PROJECTION);
    glLoadMatrixd(proj.data());
    glMatrixMode(GL_MODELVIEW);
    glLoadMatrixd(view.data());

    const double gz = frame_.valid ? frame_.position.z() : 0.0;
    if (layers_.grid) {
      drawGrid(gz);
    }
    if (!frame_.valid) {
      return;
    }
    if (layers_.surface || layers_.esdf) {
      drawSurfaceAndEsdf();
    }
    if (layers_.occupancy) {
      drawOccupancyVoxels();
    }
    drawMapPoints();
    if (layers_.trail) {
      drawPolyline(trail_, 0.45F, 0.54F, 0.94F, 2.0F);
    }
    if (layers_.global_route && frame_.global_status == 1) {
      drawPolyline(frame_.global_route, 0.95F, 0.76F, 0.30F, 3.0F);
    }
    if (layers_.local_trajectory && frame_.local_status == 1) {
      drawPolyline(frame_.local_trajectory, 0.20F, 0.85F, 0.60F, 3.5F);
    }
    if (layers_.dynamic_obstacles) {
      drawDynamicObstacles();
    }
    if (layers_.robot_box) {
      drawRobotBox();
    }
    if (layers_.tf_frames) {
      drawTfFrames();
    }
    drawGoalPreview();
  }

  void GlViewport::drawGrid(double z) const {
    const core::Vec3d focus = (follow_ && frame_.valid) ? frame_.position
                                                        : target_;
    const double step = distance_ > 35.0 ? 2.0 : 1.0;
    const double span = std::max(20.0, step * 20.0);
    const double cx = std::round(focus.x() / step) * step;
    const double cy = std::round(focus.y() / step) * step;
    glLineWidth(1.0F);
    glBegin(GL_LINES);
    for (double x = cx - span; x <= cx + span + 1e-6; x += step) {
      const bool major =
          std::abs(std::round(x / (step * 5.0)) * (step * 5.0) - x) < 1e-4;
      if (major) {
        glColor4f(0.24F, 0.30F, 0.39F, 0.70F);
      } else {
        glColor4f(0.16F, 0.20F, 0.27F, 0.42F);
      }
      glVertex3d(x, cy - span, z - 0.005);
      glVertex3d(x, cy + span, z - 0.005);
    }
    for (double y = cy - span; y <= cy + span + 1e-6; y += step) {
      const bool major =
          std::abs(std::round(y / (step * 5.0)) * (step * 5.0) - y) < 1e-4;
      if (major) {
        glColor4f(0.24F, 0.30F, 0.39F, 0.70F);
      } else {
        glColor4f(0.16F, 0.20F, 0.27F, 0.42F);
      }
      glVertex3d(cx - span, y, z - 0.005);
      glVertex3d(cx + span, y, z - 0.005);
    }
    glEnd();
    drawAxisTriad({0.0, 0.0, z}, core::Quaterniond::Identity(), 1.5, 2.5F);
  }

  void GlViewport::drawMapPoints() const {
    if (layers_.map && !map_xyz_.empty()) {
      glPointSize(layers_.point_size);
      glEnableClientState(GL_VERTEX_ARRAY);
      glEnableClientState(GL_COLOR_ARRAY);
      glVertexPointer(3, GL_FLOAT, 0, map_xyz_.data());
      glColorPointer(4, GL_FLOAT, 0, map_rgba_.data());
      glDrawArrays(GL_POINTS, 0, static_cast<GLsizei>(map_xyz_.size() / 3));
      glDisableClientState(GL_COLOR_ARRAY);
      glDisableClientState(GL_VERTEX_ARRAY);
    }
    if (layers_.scan && !scan_xyz_.empty()) {
      glPointSize(layers_.point_size + 0.8F);
      glColor4f(0.35F, 0.96F, 1.0F, 0.95F);
      glEnableClientState(GL_VERTEX_ARRAY);
      glVertexPointer(3, GL_FLOAT, 0, scan_xyz_.data());
      glDrawArrays(GL_POINTS, 0, static_cast<GLsizei>(scan_xyz_.size() / 3));
      glDisableClientState(GL_VERTEX_ARRAY);
    }
    if (layers_.m_detector && !mdetector_xyz_.empty()) {
      glPointSize(layers_.point_size + 2.5F);
      glColor4f(1.0F, 0.28F, 0.56F, 1.0F);
      glEnableClientState(GL_VERTEX_ARRAY);
      glVertexPointer(3, GL_FLOAT, 0, mdetector_xyz_.data());
      glDrawArrays(GL_POINTS, 0,
                   static_cast<GLsizei>(mdetector_xyz_.size() / 3));
      glDisableClientState(GL_VERTEX_ARRAY);
    }
  }

  void GlViewport::drawOccupancyVoxels() const {
    if (frame_.occupancy_points.empty() || frame_.occupancy_resolution_m <= 0) {
      return;
    }
    const double h = frame_.occupancy_resolution_m * 0.5;
    glBegin(GL_QUADS);
    for (const auto& p : frame_.occupancy_points) {
      const double x = p.x(), y = p.y(), z = p.z();
      const float shade_top = 0.72F, shade_side = 0.50F;
      const float tint = static_cast<float>(
          std::clamp(z * 0.25 + 0.35, 0.2, 1.0));
      glColor4f(0.38F * shade_top, 0.48F * shade_top + 0.18F * tint,
                0.85F * shade_top, 0.78F);
      glVertex3d(x - h, y - h, z + h);
      glVertex3d(x + h, y - h, z + h);
      glVertex3d(x + h, y + h, z + h);
      glVertex3d(x - h, y + h, z + h);
      glColor4f(0.36F * shade_side, 0.46F * shade_side + 0.14F * tint,
                0.80F * shade_side, 0.78F);
      glVertex3d(x - h, y - h, z - h);
      glVertex3d(x + h, y - h, z - h);
      glVertex3d(x + h, y - h, z + h);
      glVertex3d(x - h, y - h, z + h);
      glVertex3d(x - h, y + h, z - h);
      glVertex3d(x + h, y + h, z - h);
      glVertex3d(x + h, y + h, z + h);
      glVertex3d(x - h, y + h, z + h);
      glVertex3d(x - h, y - h, z - h);
      glVertex3d(x - h, y + h, z - h);
      glVertex3d(x - h, y + h, z + h);
      glVertex3d(x - h, y - h, z + h);
      glVertex3d(x + h, y - h, z - h);
      glVertex3d(x + h, y + h, z - h);
      glVertex3d(x + h, y + h, z + h);
      glVertex3d(x + h, y - h, z + h);
    }
    glEnd();
  }

  void GlViewport::drawSurfaceAndEsdf() const {
    glDepthMask(GL_FALSE);
    if (layers_.surface && !frame_.surface_points.empty()) {
      const double h = std::max(0.03, frame_.surface_resolution_m * 0.48);
      static constexpr std::array<std::array<float, 3>, 9> palette = {
          {
           {0.16F, 0.20F, 0.26F},
           {0.22F, 0.72F, 0.48F},
           {0.92F, 0.78F, 0.32F},
           {0.95F, 0.56F, 0.26F},
           {0.94F, 0.32F, 0.42F},
           {0.89F, 0.22F, 0.34F},
           {0.32F, 0.86F, 0.85F},
           {0.65F, 0.47F, 0.82F},
           {0.52F, 0.58F, 0.66F},
           }
      };
      glBegin(GL_QUADS);
      for (std::size_t i = 0; i < frame_.surface_points.size(); ++i) {
        const int t = i < frame_.surface_types.size() ? frame_.surface_types[i]
                                                      : 0;
        const auto& c = palette[(t >= 0 && t < 9) ? t : 0];
        const auto& p = frame_.surface_points[i];
        glColor4f(c[0], c[1], c[2], 0.38F);
        glVertex3d(p.x() - h, p.y() - h, p.z());
        glVertex3d(p.x() + h, p.y() - h, p.z());
        glVertex3d(p.x() + h, p.y() + h, p.z());
        glVertex3d(p.x() - h, p.y() + h, p.z());
      }
      glEnd();
    }
    if (layers_.esdf && !frame_.esdf_points.empty()) {
      const double h = 0.07;
      glBegin(GL_QUADS);
      for (std::size_t i = 0;
           i < frame_.esdf_points.size() && i < frame_.esdf_distances.size();
           ++i) {
        const double d = std::clamp(frame_.esdf_distances[i] / 2.0, 0.0, 1.0);
        const float r = static_cast<float>(d < 0.5 ? 0.96
                                                   : 0.96 - (d - 0.5) * 1.4);
        const float g = static_cast<float>(d < 0.5 ? 0.25 + d * 1.2
                                                   : 0.85 - (d - 0.5) * 0.4);
        const float b = static_cast<float>(d < 0.5 ? 0.20
                                                   : 0.20 + (d - 0.5) * 1.5);
        const auto& p = frame_.esdf_points[i];
        glColor4f(r, g, b, 0.48F);
        glVertex3d(p.x() - h, p.y() - h, p.z());
        glVertex3d(p.x() + h, p.y() - h, p.z());
        glVertex3d(p.x() + h, p.y() + h, p.z());
        glVertex3d(p.x() - h, p.y() + h, p.z());
      }
      glEnd();
    }
    glDepthMask(GL_TRUE);
  }

  void GlViewport::drawDynamicObstacles() const {
    constexpr int kSegs = 20;
    for (const auto& obs : frame_.dynamic_obstacles) {
      const double r = std::max(0.15, obs.radius_m);
      const double z0 = obs.position.z() - 0.05;
      const double z1 = obs.position.z() + 0.72;
      const bool mdet = obs.source == "m_detector" || obs.source == "hybrid";
      glDepthMask(GL_FALSE);
      glColor4f(mdet ? 1.0F : 0.98F, mdet ? 0.26F : 0.44F, mdet ? 0.54F : 0.22F,
                0.35F);
      glBegin(GL_QUAD_STRIP);
      for (int i = 0; i <= kSegs; ++i) {
        const double a = (2.0 * kPi * i) / kSegs;
        const double x = obs.position.x() + r * std::cos(a);
        const double y = obs.position.y() + r * std::sin(a);
        glVertex3d(x, y, z0);
        glVertex3d(x, y, z1);
      }
      glEnd();
      glDepthMask(GL_TRUE);

      glLineWidth(2.0F);
      glColor4f(mdet ? 1.0F : 1.0F, mdet ? 0.42F : 0.60F, mdet ? 0.68F : 0.30F,
                0.95F);
      glBegin(GL_LINE_LOOP);
      for (int i = 0; i < kSegs; ++i) {
        const double a = (2.0 * kPi * i) / kSegs;
        glVertex3d(obs.position.x() + r * std::cos(a),
                   obs.position.y() + r * std::sin(a), z1);
      }
      glEnd();
      if (obs.velocity.head<2>().norm() > 0.05) {
        glLineWidth(2.8F);
        glColor3f(0.98F, 0.82F, 0.24F);
        glBegin(GL_LINES);
        const core::Vec3d base = obs.position + core::Vec3d(0.0, 0.0, 0.35);
        const core::Vec3d tip = base + obs.velocity * 1.2;
        glVertex3dv(base.data());
        glVertex3dv(tip.data());
        glEnd();
      }
    }
  }

  void GlViewport::drawRobotBox() const {
    const Eigen::Matrix3d rot =
        frame_.orientation.normalized().toRotationMatrix();
    const auto xf = [&](double lx, double ly, double lz) {
      return (frame_.position + rot * core::Vec3d(lx, ly, lz)).eval();
    };
    const double hx = frame_.robot_length_m * 0.5;
    const double hy = frame_.robot_width_m * 0.5;
    const double hz = frame_.robot_height_m;
    const std::array<core::Vec3d, 8> c = {
        {
         xf(-hx, -hy, 0.0),
         xf(hx, -hy, 0.0),
         xf(hx, hy, 0.0),
         xf(-hx, hy, 0.0),
         xf(-hx, -hy, hz),
         xf(hx, -hy, hz),
         xf(hx, hy, hz),
         xf(-hx, hy, hz),
         }
    };
    const bool ok = frame_.state_status == 1;
    glLineWidth(2.2F);
    glColor3f(ok ? 0.20F : 0.96F, ok ? 0.95F : 0.62F, ok ? 0.78F : 0.15F);
    static constexpr int edges[12][2] = {
        {0, 1},
        {1, 2},
        {2, 3},
        {3, 0},
        {4, 5},
        {5, 6},
        {6, 7},
        {7, 4},
        {0, 4},
        {1, 5},
        {2, 6},
        {3, 7}
    };
    glBegin(GL_LINES);
    for (const auto& e : edges) {
      glVertex3dv(c[e[0]].data());
      glVertex3dv(c[e[1]].data());
    }
    const core::Vec3d tail = xf(-hx * 0.3, 0.0, hz * 0.6);
    const core::Vec3d nose = xf(hx + 0.30, 0.0, hz * 0.6);
    glVertex3dv(tail.data());
    glVertex3dv(nose.data());
    glEnd();
    if (frame_.velocity.head<2>().norm() > 0.05) {
      glLineWidth(2.6F);
      glColor3f(0.22F, 0.74F, 0.98F);
      glBegin(GL_LINES);
      const core::Vec3d v0 = frame_.position + core::Vec3d(0.0, 0.0, 0.25);
      const core::Vec3d v1 = v0 + frame_.velocity * 0.7;
      glVertex3dv(v0.data());
      glVertex3dv(v1.data());
      glEnd();
    }
  }

  void GlViewport::drawPolyline(const std::vector<core::Vec3d>& pts, float r,
                                float g, float b, float width) const {
    if (pts.size() < 2) {
      return;
    }
    glLineWidth(width);
    glColor3f(r, g, b);
    glBegin(GL_LINE_STRIP);
    for (const auto& p : pts) {
      glVertex3dv(p.data());
    }
    glEnd();
  }

  void GlViewport::drawTfFrames() const {
    for (const auto& f : frame_.frames) {
      drawAxisTriad(f.position, f.orientation, 0.45, 2.0F);
    }
    drawAxisTriad(frame_.position, frame_.orientation, 0.65, 2.4F);
  }

  void GlViewport::drawGoalPreview() const {
    if (layers_.goal_marker && frame_.goal_task == 1) {
      glLineWidth(2.4F);
      glColor3f(0.96F, 0.44F, 0.70F);
      glBegin(GL_LINE_LOOP);
      for (int i = 0; i < 24; ++i) {
        const double a = (2.0 * kPi * i) / 24.0;
        glVertex3d(frame_.goal_target.x() + 0.25 * std::cos(a),
                   frame_.goal_target.y() + 0.25 * std::sin(a),
                   frame_.goal_target.z() + 0.05);
      }
      glEnd();
    }
    if (dragging_goal_) {
      glLineWidth(3.5F);
      glColor3f(1.0F, 0.40F, 0.72F);
      glBegin(GL_LINES);
      glVertex3dv(goal_start_.data());
      const core::Vec3d tip(goal_start_.x() + 0.8 * std::cos(goal_yaw_),
                            goal_start_.y() + 0.8 * std::sin(goal_yaw_),
                            goal_start_.z() + 0.05);
      glVertex3dv(tip.data());
      glEnd();
    }
    if (!measure_pts_.empty()) {
      glLineWidth(2.5F);
      glColor3f(0.98F, 0.86F, 0.48F);
      if (measure_pts_.size() == 2) {
        glBegin(GL_LINES);
        glVertex3dv(measure_pts_[0].data());
        glVertex3dv(measure_pts_[1].data());
        glEnd();
      }
      glPointSize(8.0F);
      glBegin(GL_POINTS);
      for (const auto& p : measure_pts_) {
        glVertex3dv(p.data());
      }
      glEnd();
    }
  }

  void GlViewport::mousePressEvent(QMouseEvent* event) {
    last_mouse_ = event->pos();
    const double gz = frame_.valid ? frame_.position.z() : 0.0;
    if (tool_ == ToolMode::kGoal && event->button() == Qt::LeftButton
        && !(event->modifiers() & Qt::ShiftModifier)) {
      if (unprojectToGround(event->pos(), gz, goal_start_)) {
        goal_yaw_ = 0.0;
        dragging_goal_ = true;
        update();
      }
      return;
    }
    if (tool_ == ToolMode::kMeasure && event->button() == Qt::LeftButton) {
      core::Vec3d hit;
      if (unprojectToGround(event->pos(), gz, hit)) {
        if (measure_pts_.size() >= 2) {
          measure_pts_.clear();
        }
        measure_pts_.push_back(hit);
        if (measure_pts_.size() == 2) {
          const double d = (measure_pts_[1] - measure_pts_[0]).head<2>().norm();
          emit measureUpdated(QString("水平距离: %1 m").arg(d, 0, 'f', 3));
        } else {
          emit measureUpdated("已选起点，请点击终点");
        }
        update();
      }
      return;
    }
    if (event->button() == Qt::RightButton
        || event->button() == Qt::MiddleButton
        || (event->button() == Qt::LeftButton
            && (event->modifiers() & Qt::ShiftModifier))
        || (top_down_ && event->button() == Qt::LeftButton)) {
      dragging_pan_ = true;
      follow_ = false;
    } else if (event->button() == Qt::LeftButton) {
      dragging_orbit_ = true;
    }
  }

  void GlViewport::mouseMoveEvent(QMouseEvent* event) {
    const double gz = frame_.valid ? frame_.position.z() : 0.0;
    core::Vec3d ground;
    if (unprojectToGround(event->pos(), gz, ground)) {
      emit hoverChanged(ground.x(), ground.y(), ground.z(), true);
    } else {
      emit hoverChanged(0, 0, 0, false);
    }
    const QPoint delta = event->pos() - last_mouse_;
    last_mouse_ = event->pos();
    if (dragging_goal_) {
      if (unprojectToGround(event->pos(), gz, ground)) {
        const double dx = ground.x() - goal_start_.x();
        const double dy = ground.y() - goal_start_.y();
        if (std::hypot(dx, dy) > 0.03) {
          goal_yaw_ = std::atan2(dy, dx);
        }
        update();
      }
      return;
    }
    if (dragging_orbit_ && !top_down_) {
      azimuth_ += delta.x() * 0.008;
      elevation_ = std::clamp(elevation_ + delta.y() * 0.008, 0.08, 1.54);
      update();
    } else if (dragging_pan_) {
      const double scale = distance_ * 0.0018;
      if (top_down_) {
        target_.x() -= delta.x() * scale;
        target_.y() += delta.y() * scale;
      } else {
        const double dx = -delta.x() * scale;
        const double dy = delta.y() * scale;
        target_.x() += std::cos(azimuth_) * dx + std::sin(azimuth_) * dy;
        target_.y() += -std::sin(azimuth_) * dx + std::cos(azimuth_) * dy;
      }
      update();
    }
  }

  void GlViewport::mouseReleaseEvent(QMouseEvent* event) {
    if (dragging_goal_ && event->button() == Qt::LeftButton) {
      dragging_goal_ = false;
      emit goalPicked(goal_start_.x(), goal_start_.y(), goal_start_.z(),
                      goal_yaw_);
      update();
    }
    dragging_orbit_ = false;
    dragging_pan_ = false;
  }

  void GlViewport::wheelEvent(QWheelEvent* event) {
    const double factor = std::exp(-event->angleDelta().y() * 0.0012);
    distance_ = std::clamp(distance_ * factor, 1.2, 220.0);
    update();
  }
}  // namespace pure::ui
