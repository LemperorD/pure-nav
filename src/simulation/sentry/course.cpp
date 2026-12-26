#include "course.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "astar_planner/astar_algorithm.hpp"

namespace pure::simulation::sentry {
  namespace {
    constexpr double kPi = 3.141592653589793;
    constexpr double kExtended = 1.57;
    constexpr double kCruise = 1.75;
    constexpr double kSpin = 3.5;
    constexpr double kDt = .02;
    constexpr double kClearance = .25;  // 收拢后上沿约 0.238 m，留出姿态余量。
    constexpr double kRadius = .52;     // 覆盖收拢时前伸的云台和离散栅格误差。
    constexpr mjtByte kFloorMask[6] = {1, 0, 0, 0, 0, 0};
    constexpr mjtByte kObstacles[6] = {0, 1, 0, 0, 0, 0};
    constexpr mjtByte kGate[6] = {0, 0, 1, 0, 0, 0};
    constexpr mjtByte kWorld[6] = {1, 1, 1, 0, 0, 0};

    mjModel* load() {
      char error[1024]{};
      auto* model = mj_loadXML(PURE_NAV_SENTRY_SCENE, nullptr, error,
                               sizeof(error));
      if (!model) {
        throw std::runtime_error(error);
      }
      return model;
    }
    mjData* initialize(mjModel* m) {
      auto* d = mj_makeData(m);
      if (!d) {
        throw std::runtime_error("MuJoCo allocation failed");
      }
      mj_forward(m, d);
      return d;
    }
    int index(Point p) {
      if (!p.allFinite() || std::abs(p.x()) >= Field::width * Field::cell * .5
          || std::abs(p.y()) >= Field::height * Field::cell * .5) {
        return -1;
      }
      int x = static_cast<int>(p.x() / Field::cell + Field::width * .5);
      int y = static_cast<int>(p.y() / Field::cell + Field::height * .5);
      return x < Field::width && y < Field::height ? y * Field::width + x : -1;
    }
    Point world(double x, double y) {
      return {(x - Field::width * .5) * Field::cell,
              (y - Field::height * .5) * Field::cell};
    }
    double wrap(double a) {
      return std::remainder(a, 2 * kPi);
    }
  }  // namespace

  Field::Field(const mjModel* m, const mjData* d)
      : surface(width * height, kWall), costs(width * height, 0) {
    // 分开对支撑面、立障和顶棚投射竖直射线，避免把横梁顶面当成道路。
    const double down[3] = {0, 0, -1}, up[3] = {0, 0, 1};
    for (int y = 0; y < height; ++y) {
      for (int x = 0; x < width; ++x) {
        const auto p = world(x + .5, y + .5);
        double origin[3] = {p.x(), p.y(), 3};
        int id = -1;
        double z = mj_ray(m, d, origin, down, kFloorMask, true, -1, &id,
                          nullptr);
        if (z < 0
            || mj_ray(m, d, origin, down, kObstacles, true, -1, &id, nullptr)
                   >= 0) {
          continue;
        }
        origin[2] -= z;
        double clearance = mj_ray(m, d, origin, up, kGate, true, -1, &id,
                                  nullptr);
        if (clearance >= 0 && clearance < kClearance) {
          continue;
        }
        surface[y * width + x] = clearance >= 0   ? kBeam
                               : origin[2] > .005 ? kDeck
                                                  : kFloor;
      }
    }
    for (int i = 0; i < m->ngeom; ++i) {
      if (m->geom_group[i] == 2) {
        beams.push_back(i);
      }
    }
    const int r = static_cast<int>(std::ceil(kRadius / cell));
    for (int i = 0; i < width * height; ++i) {
      if (surface[i] != kWall) {
        continue;
      }
      for (int dy = -r; dy <= r; ++dy) {
        for (int dx = -r; dx <= r; ++dx) {
          int x = i % width + dx, y = i / width + dy;
          if (x >= 0 && x < width && y >= 0 && y < height
              && std::hypot(dx, dy) * cell <= kRadius) {
            costs[y * width + x] = 255;
          }
        }
      }
    }
  }
  bool Field::free(Point p) const {
    int id = index(p);
    return id >= 0 && !costs[id];
  }
  bool Field::clear(Point from, Point to) const {
    if (!free(from) || !free(to)) {
      return false;
    }
    int steps = std::max(
        1, static_cast<int>(std::ceil((to - from).norm() / (cell * .2))));
    for (int i = 1; i < steps; ++i) {
      if (!free(from + (to - from) * (double(i) / steps))) {
        return false;
      }
    }
    return true;
  }
  std::vector<Point> Field::plan(Point from, Point to) const {
    const int a = index(from), b = index(to);
    std::vector<std::pair<double, double>> path;
    if (a < 0 || b < 0
        || !astar_planner::generatePath(costs, width, height, a % width,
                                        a / width, b % width, b / width,
                                        path)) {
      return {};
    }
    std::vector<Point> result;
    for (const auto& [x, y] : path) {
      result.push_back(world(x, y));
    }
    result.back() = to;
    return result;
  }

  Course::Course(bool use_lio)
      : model_(load(), mj_deleteModel),
        data_(initialize(model_.get()), mj_deleteData),
        field(model(), data()),
        estimating(use_lio) {
    auto id = [&](mjtObj type, const char* name) {
      int i = mj_name2id(model(), type, name);
      if (i < 0) {
        throw std::runtime_error(std::string("missing sentry component ")
                                 + name);
      }
      return i;
    };
    lidar_ = id(mjOBJ_SITE, "lidar");
    fold_ = model()->jnt_qposadr[id(mjOBJ_JOINT, "fold")];
    yaw_ = model()->jnt_qposadr[id(mjOBJ_JOINT, "yaw")];
    pitch_ = model()->jnt_qposadr[id(mjOBJ_JOINT, "pitch")];
    if (model()->nq != 14 || model()->nu != 3 || field.beams.size() != 2) {
      throw std::runtime_error("invalid sentry course");
    }
    reset();
  }
  Point Course::position() const {
    return {data()->qpos[0], data()->qpos[1]};
  }
  Point Course::velocity() const {
    return {data()->qvel[0], data()->qvel[1]};
  }
  double Course::yaw() const {
    const auto* q = data()->qpos + 3;
    return std::atan2(2 * (q[0] * q[3] + q[1] * q[2]),
                      1 - 2 * (q[2] * q[2] + q[3] * q[3]));
  }
  double Course::fold() const {
    return std::clamp(1 + data()->qpos[fold_] / kExtended, 0., 1.);
  }
  void Course::record(const std::filesystem::path& directory) {
    if (!directory.empty() && (!estimating || ticks_)) {
      throw std::logic_error("MCAP requires a new Point-LIO run");
    }
    lio_.record(directory);
  }
  void Course::finishRecording() {
    lio_.finish();
  }
  void Course::reset(bool demo) {
    finishRecording();
    auto* d = data();
    mj_resetData(model(), d);
    d->qpos[fold_] = -kExtended;
    d->qpos[pitch_] = kExtended;
    mj_forward(model(), d);
    lift_ = kExtended;
    entry_side_ = 0;
    under_ = false;
    phase = Phase::kSpin;
    reached = contacts = crossings = 0;
    heading_ = sensor_heading = travelled = max_rate = 0;
    min_gap = 1;
    spin = true;
    cancel();
    trail = {position()};
    points.clear();
    ticks_ = estimates = 0;
    tracking = false;
    estimate = position();
    worst = residual = 0;
    if (estimating) {
      // 雷达和 IMU 固连于大 yaw。零位时两者与底盘同向，偏移含转轴高度。
      mount_ = Eigen::Map<const core::Vec3d>(d->site_xpos + 3 * lidar_)
             - Eigen::Map<const core::Vec3d>(d->qpos);
      lio_.reset(model(), d, lidar_);
    }
    scan();
    if (demo) {
      touring = setRoute(stops[0]);
    }
  }
  void Course::cancel() {
    touring = arrived = rejected = manual_active = false;
    route.clear();
  }
  bool Course::setRoute(Point target) {
    route = field.plan(estimate, target);
    rejected = route.empty();
    return !rejected;
  }
  bool Course::navigate(Point target) {
    cancel();
    return setRoute(target);
  }
  Point Course::track() {
    if (route.empty()) {
      return Point::Zero();
    }
    Point p = estimate;
    const double distance = (route.back() - p).norm();
    if (distance < .09 && velocity().norm() < .23) {
      ++reached;
      if (!touring || reached >= static_cast<int>(stops.size())) {
        cancel();
        arrived = true;
      } else if (!setRoute(stops[reached])) {
        touring = false;
      }
      return Point::Zero();
    }
    // 在未走完的 A* 路径上选取最远可见前视点，不能跨越膨胀后的墙角。
    size_t next = 0;
    for (size_t i = 0; i < route.size() && (route[i] - p).norm() < .65; ++i) {
      if (field.clear(p, route[i])) {
        next = i;
      }
    }
    route.erase(route.begin(), route.begin() + next);
    if (!field.clear(p, route.front())) {
      setRoute(route.back());
      return Point::Zero();
    }
    const Point delta = route.front() - p;
    return delta.normalized()
         * std::min({kCruise, 3. * distance, 5. * delta.norm()});
  }
  void Course::posture(Point& v, double& w) {
    // 横梁沿 Y 轴，按车体扫掠范围提前制动。即使取消、倒车或改目标，
    // 只要尾部还没离开梁区就不允许抬头。用实测关节角决定何时放行。
    double x = 100;
    for (int id : field.beams) {
      const double* g = data()->geom_xpos + 3 * id;
      if (std::abs(estimate.y() - g[1]) < 1.4) {
        x = estimate.x() - g[0];
      }
    }
    const double dx = std::abs(x);
    if ((phase == Phase::kSpin || phase == Phase::kUnfolding) && dx < 1.18) {
      phase = Phase::kBraking;
      entry_side_ = x > 0 ? 1 : -1;
    }
    if (phase == Phase::kBraking && velocity().norm() < .08
        && std::abs(data()->qvel[5]) < .12) {
      phase = Phase::kFolding;
    }
    if (phase == Phase::kFolding && fold() > .975
        && std::abs(data()->qpos[pitch_]) < .05
        && std::abs(wrap(yaw() + data()->qpos[yaw_] - heading_)) < .055) {
      phase = Phase::kPassage;
    }
    if (phase == Phase::kPassage && dx > 1.34) {
      if (under_ && x * entry_side_ < 0) {
        ++crossings;
      }
      under_ = false;
      phase = Phase::kUnfolding;
    }
    if (phase == Phase::kUnfolding && fold() < .035
        && data()->qpos[pitch_] > 1.51) {
      phase = Phase::kSpin;
    }
    if (phase != Phase::kSpin) {
      w = 0;
      if (phase == Phase::kPassage) {
        v /= std::max(1., v.norm() / .98);
      } else {
        v.setZero();
      }
    }
    const bool low = phase == Phase::kFolding || phase == Phase::kPassage;
    lift_ += std::clamp((low ? 0. : kExtended) - lift_, -3.1 * kDt, 3.1 * kDt);
    if (phase == Phase::kSpin) {
      heading_ = .68 * std::sin(data()->time * 1.75);
    } else if (phase != Phase::kUnfolding) {
      heading_ = 0;
    }
  }

  void Course::drive(Point v, double w) {
    auto* d = data();
    const auto* m = model();
    // 四个低摩擦球接触近似全向轮，底盘力和扭矩受限。轮速只驱动可视关节。
    for (int i = 0; i < 10; ++i) {
      Point force = (v - velocity()) * 370;
      force /= std::max(1., force.norm() / 128.);
      d->qfrc_applied[0] = force.x();
      d->qfrc_applied[1] = force.y();
      d->qfrc_applied[5] = std::clamp(24. * (w - d->qvel[5]), -19., 19.);
      for (int j = 0; j < 4; ++j) {
        double a = yaw() + j * kPi / 2;
        d->qvel[6 + j] = (velocity().dot(Point(-std::sin(a), std::cos(a)))
                          + .241898 * d->qvel[5])
                       / .06298;
      }
      // 航向保持使用底盘角速度前馈，折臂和俯仰以相反角度同步运动。
      d->ctrl[0] = std::clamp(
          14. * wrap(heading_ - yaw() - d->qpos[yaw_]) - d->qvel[5], -10., 10.);
      d->ctrl[1] = -lift_;
      d->ctrl[2] = lift_;
      mj_step(m, d);
      // implicitfast 留下本次积分所用的传感器读数。LioSlam::advance 用
      // 右端样本传播刚结束的区间，故用步末时间标记，不能被下一次
      // mj_forward 覆盖。这里按区间零阶保持建模。
      if (estimating) {
        lio_.sample(d);
      }
      max_rate = std::max(max_rate, std::abs(d->qvel[5]));
      for (int j = 0; j < d->ncon; ++j) {
        const auto& c = d->contact[j];
        if (m->geom_group[c.geom[0]] != 0 && m->geom_group[c.geom[1]] != 0) {
          ++contacts;
        }
      }
    }
    mj_forward(m, d);
    sensor_heading = wrap(yaw() + d->qpos[yaw_]);
  }
  // 收拢时雷达或云台底座可能高于俯仰头。逐顶点测量 CAD，基本体取
  // 局部包围盒沿世界 Z 的支撑点。整车任一部位到达梁区就保守检查全车。
  void Course::measureClearance() {
    const auto* m = model();
    const auto* d = data();
    for (int g : field.beams) {
      const auto* beam = d->geom_xpos + 3 * g;
      if (std::abs(beam[0] - position().x()) > kRadius + m->geom_size[3 * g]
          || std::abs(beam[1] - position().y())
                 > kRadius + m->geom_size[3 * g + 1]) {
        continue;
      }
      under_ = true;
      double top = 0;
      for (int i = 0; i < m->ngeom; ++i) {
        if (m->geom_group[i] != 3 && m->geom_group[i] != 5) {
          continue;
        }
        const double z = d->geom_xpos[3 * i + 2];
        const auto* row = d->geom_xmat + 9 * i + 6;
        if (m->geom_type[i] == mjGEOM_MESH) {
          int mesh = m->geom_dataid[i];
          const float* vertex = m->mesh_vert + 3 * m->mesh_vertadr[mesh];
          for (int j = 0; j < m->mesh_vertnum[mesh]; ++j, vertex += 3) {
            top = std::max(top, z + row[0] * vertex[0] + row[1] * vertex[1]
                                    + row[2] * vertex[2]);
          }
        } else {
          double high = z;
          for (int j = 0; j < 3; ++j) {
            high += std::abs(row[j]) * m->geom_aabb[6 * i + 3 + j];
          }
          top = std::max(top, high);
        }
      }
      min_gap = std::min(min_gap, beam[2] - m->geom_size[3 * g + 2] - top);
    }
  }
  void Course::advance(Point manual, double turn) {
    const Point p = position();
    if (!manual.allFinite() || !std::isfinite(turn)) {
      throw std::invalid_argument("non-finite manual velocity");
    }
    manual /= std::max(1., manual.norm() / kCruise);
    turn = std::clamp(turn, -kSpin, kSpin);
    const bool drive_manually = manual.squaredNorm() > 0 || turn != 0;
    if (drive_manually) {
      cancel();
    }
    manual_active = drive_manually;
    Point v = Point::Zero();
    if (!estimating || tracking) {
      v = manual_active ? manual : track();
    }
    double w = manual_active
                 ? turn
                 : (spin && (!route.empty() || arrived) ? kSpin : 0.);
    if (estimating && !tracking) {
      w = 0;
    }
    posture(v, w);
    // 手动驾驶可以一直满速朝墙开。按 5 m/s² 制动距离加 80 ms
    // 控制和力跟踪余量预判，避免冲入膨胀区后连反向指令也被拦截。
    const double horizon = manual_active ? .08 + v.norm() / 10. : .10;
    if (!field.clear(estimate, estimate + v * horizon)) {
      v.setZero();
      if (!route.empty()) {
        setRoute(route.back());
      }
    }
    const auto before = velocity();
    drive(v, w);
    measureClearance();
    // 10 Hz 定位帧之间用模拟底盘速度短时积分，控制环不读取真值位置。
    if (estimating) {
      estimate += (before + velocity()) * (.5 * kDt);
    } else {
      estimate = position();
    }
    if (++ticks_ % 5 == 0) {
      scan();
    }
    travelled += (position() - p).norm();
    if ((estimate - trail.back()).norm() > .065) {
      trail.push_back(estimate);
      if (trail.size() > 1800) {
        trail.erase(trail.begin(), trail.begin() + 200);
      }
    }
  }
  void Course::scan() {
    const auto* d = data();
    const auto* origin = d->site_xpos + 3 * lidar_;
    const auto* rot = d->site_xmat + 9 * lidar_;
    constexpr int cols = 360, rows = 12;
    // 射线以传感器系生成。世界系方向只用于求交，估计器仅收到量距与局部方向。
    static const auto beams = [] {
      std::array<core::Vec3d, cols * rows> rays;
      for (int r = 0; r < rows; ++r) {
        const double el = (-24. + r * 4.) * kPi / 180;
        for (int i = 0; i < cols; ++i) {
          const double a = i * 2 * kPi / cols;
          rays[r * cols + i] = {std::cos(el) * std::cos(a),
                                std::cos(el) * std::sin(a), std::sin(el)};
        }
      }
      return rays;
    }();
    std::array<double, 3 * cols * rows> directions;
    std::array<double, cols * rows> distances;
    for (size_t i = 0; i < beams.size(); ++i) {
      mju_mulMatVec3(directions.data() + 3 * i, rot, beams[i].data());
    }
    mj_multiRay(model(), data(), origin, directions.data(), kWorld, true, -1,
                nullptr, distances.data(), nullptr, cols * rows, 20.);
    points.clear();
    std::vector<core::LidarPoint> hits;
    hits.reserve(beams.size());
    for (size_t i = 0; i < distances.size(); ++i) {
      if (distances[i] > .3 && distances[i] < 20.) {
        core::LidarPoint hit;
        hit.position = (distances[i] * beams[i]).cast<float>();
        hits.push_back(hit);
      }
    }
    core::Pose3D sensor;
    if (estimating) {
      if (!ticks_) {
        return;
      }
      auto state = lio_.update(hits);
      tracking = state.state == core::LocalizationState::kTracking;
      if (!tracking) {
        return;
      }
      sensor = state.pose;
      const Point measured =
          (sensor.position - sensor.orientation * mount_).head<2>();
      // 用最近 100 ms 的底盘速度积分校验定位。单帧偏离超过 1.5 个
      // 栅格时停车，避免仍标为 Tracking 的跳变把车引向墙体。
      if (!measured.allFinite()
          || (measured - estimate).norm() > 1.5 * Field::cell) {
        tracking = false;
        return;
      }
      estimate = measured;
      residual = (position() - estimate).norm();
      worst = std::max(worst, residual);
      ++estimates;
    } else {
      sensor.position = Eigen::Map<const core::Vec3d>(origin);
      sensor.orientation =
          Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(rot);
    }
    for (const auto& hit : hits) {
      points.push_back(sensor.position
                       + sensor.orientation * hit.position.cast<double>());
    }
  }
}  // namespace pure::simulation::sentry
