#include "visual/qt_viewer.hpp"

#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <QAction>
#include <QActionGroup>
#include <QApplication>
#include <QDockWidget>
#include <QDoubleSpinBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QPlainTextEdit>
#include <QSlider>
#include <QStatusBar>
#include <QTimer>
#include <QToolBar>
#include <QTreeWidget>
#include <QVBoxLayout>
#include <chrono>
#include <cmath>
#include <csignal>
#include <fstream>
#include <iomanip>
#include <sstream>

#include "visual/gl_viewport.hpp"
#include "visual/viewer.hpp"

namespace pure::ui {
  namespace {
    volatile std::sig_atomic_t qt_stopping = 0;
    void onQtSignal(int) {
      qt_stopping = 1;
    }

    bool parseVec3(const YAML::Node& node, core::Vec3d& out) {
      if (!node || !node.IsSequence() || node.size() != 3) {
        return false;
      }
      for (int i = 0; i < 3; ++i) {
        if (!node[i].IsScalar()) {
          return false;
        }
        const double v = node[i].as<double>();
        if (!std::isfinite(v)) {
          return false;
        }
        out[i] = v;
      }
      return true;
    }

    bool parseQuat(const YAML::Node& node, core::Quaterniond& out) {
      if (!node || !node.IsSequence() || node.size() != 4) {
        return false;
      }
      double vals[4]{};
      double norm = 0.0;
      for (int i = 0; i < 4; ++i) {
        if (!node[i].IsScalar()) {
          return false;
        }
        vals[i] = node[i].as<double>();
        if (!std::isfinite(vals[i])) {
          return false;
        }
        norm += vals[i] * vals[i];
      }
      if (norm < 1e-12) {
        return false;
      }
      out = core::Quaterniond(vals[3], vals[0], vals[1], vals[2]).normalized();
      return true;
    }

    void parseCloud(const YAML::Node& node, std::vector<core::Vec3d>& out) {
      out.clear();
      if (!node || !node["points"] || !node["points"].IsSequence()) {
        return;
      }
      out.reserve(node["points"].size());
      core::Vec3d p;
      for (const auto& item : node["points"]) {
        if (parseVec3(item, p)) {
          out.push_back(p);
        }
      }
    }

    bool loadSnapshotFile(const std::filesystem::path& path,
                          ViewerFrame& frame) {
      std::ifstream file(path, std::ios::binary | std::ios::ate);
      if (!file) {
        return false;
      }
      const auto size = file.tellg();
      if (size <= 0 || size > 8 * 1024 * 1024) {
        return false;
      }
      file.seekg(0);
      const auto root = YAML::Load(file);
      if (!root || root["version"].as<int>(0) != 1) {
        return false;
      }
      const auto state = root["state"];
      if (!state || !parseVec3(state["position"], frame.position)
          || !parseQuat(state["orientation"], frame.orientation)) {
        return false;
      }
      parseVec3(state["velocity"], frame.velocity);
      frame.state_status = state["status"].as<int>(0);
      frame.state_frame = state["frame"].as<int>(0);
      frame.session = state["session"].as<std::string>("");
      frame.sequence = state["sequence"].as<std::string>("");
      frame.published_ms = root["published_ms"].as<std::int64_t>(0);
      frame.state_age_ms = root["state_age_ms"].as<double>(0.0);
      const auto wall_ms =
          std::chrono::duration_cast<std::chrono::milliseconds>(
              std::chrono::system_clock::now().time_since_epoch())
              .count();
      const auto age = static_cast<double>(wall_ms - frame.published_ms);
      frame.stale = (age > 3000.0) || (frame.state_age_ms + age > 3000.0);
      frame.accepts_goals = root["accepts_goals"].as<bool>(false);
      if (const auto fp = root["robot_footprint"]) {
        frame.robot_length_m = fp["length_m"].as<double>(0.62);
        frame.robot_width_m = fp["width_m"].as<double>(0.62);
        frame.robot_height_m = fp["height_m"].as<double>(0.48);
      }
      if (const auto g = root["goal"]) {
        frame.goal_task = g["task"].as<int>(0);
        frame.goal_status = g["status"].as<std::string>("");
        parseVec3(g["target"], frame.goal_target);
      }
      parseCloud(root["map"], frame.map_points);
      parseCloud(root["scan"], frame.scan_points);
      parseCloud(root["m_detector_points"], frame.m_detector_points);
      if (const auto occ = root["occupancy"]) {
        frame.occupancy_resolution_m = occ["resolution_m"].as<double>(0.1);
        parseCloud(occ, frame.occupancy_points);
      }
      if (const auto surf = root["surface"]) {
        frame.surface_resolution_m = surf["resolution_m"].as<double>(0.2);
        parseCloud(surf, frame.surface_points);
        if (surf["types"] && surf["types"].IsSequence()) {
          for (const auto& t : surf["types"]) {
            frame.surface_types.push_back(t.as<int>(0));
          }
        }
      }
      if (const auto esdf = root["esdf"]) {
        parseCloud(esdf, frame.esdf_points);
        if (esdf["distances_m"] && esdf["distances_m"].IsSequence()) {
          for (const auto& d : esdf["distances_m"]) {
            frame.esdf_distances.push_back(d.as<double>(0.0));
          }
        }
      }
      if (const auto gr = root["global_route"]) {
        frame.global_status = gr["status"].as<int>(0);
        parseCloud(gr, frame.global_route);
      }
      if (const auto tr = root["trajectory"]) {
        frame.local_status = tr["status"].as<int>(0);
        frame.recovering = tr["recovering"].as<bool>(false);
        parseCloud(tr, frame.local_trajectory);
      }
      if (const auto obs_list = root["dynamic_obstacles"];
          obs_list && obs_list.IsSequence()) {
        for (const auto& item : obs_list) {
          ViewerFrame::Obstacle o;
          if (!parseVec3(item["position"], o.position)) {
            continue;
          }
          parseVec3(item["velocity"], o.velocity);
          o.id = item["id"].as<std::uint64_t>(0);
          o.radius_m = item["radius_m"].as<double>(0.35);
          o.source = item["source"].as<std::string>("");
          frame.dynamic_obstacles.push_back(std::move(o));
        }
      }
      if (const auto fl = root["frames"]; fl && fl.IsSequence()) {
        for (const auto& item : fl) {
          ViewerFrame::FramePose fp;
          if (!parseVec3(item["position"], fp.position)
              || !parseQuat(item["orientation"], fp.orientation)) {
            continue;
          }
          fp.name = item["name"].as<std::string>("");
          frame.frames.push_back(std::move(fp));
        }
      }
      if (const auto evs = root["events"]; evs && evs.IsSequence()) {
        for (const auto& item : evs) {
          ViewerFrame::EventRow e;
          e.timestamp_ms = item["timestamp_ms"].as<std::int64_t>(0);
          e.level = item["level"].as<std::string>("INFO");
          e.component = item["component"].as<std::string>("");
          e.message = item["message"].as<std::string>("");
          frame.events.push_back(std::move(e));
        }
      }
      frame.valid = true;
      return true;
    }

    bool writeAtomicJson(const std::filesystem::path& target,
                         const std::string& payload) {
      if (!target.parent_path().empty()) {
        std::filesystem::create_directories(target.parent_path());
      }
      const auto tmp = target.string() + ".tmp." + std::to_string(getpid());
      std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
      if (!out) {
        return false;
      }
      out << payload;
      out.flush();
      if (!out) {
        return false;
      }
      out.close();
      std::error_code ec;
      std::filesystem::rename(tmp, target, ec);
      return !ec;
    }
  }  // namespace

  RvizWindow::RvizWindow(std::filesystem::path snapshot,
                         std::function<bool()> stop_requested, QWidget* parent)
      : QMainWindow(parent),
        snapshot_(std::move(snapshot)),
        stop_requested_(std::move(stop_requested)) {
    setWindowTitle("Pure Nav RViz · 本地 3D 调试工作台");
    resize(1440, 880);
    viewport_ = new GlViewport(this);
    setCentralWidget(viewport_);
    buildMenusAndToolbars();
    buildDocks();
    applyDarkTheme();

    connect(viewport_, &GlViewport::goalPicked, this,
            [this](double x, double y, double z, double yaw) {
              sendGoal(x, y, z, yaw, "go");
              act_interact_->setChecked(true);
              viewport_->setToolMode(ToolMode::kInteract);
            });
    connect(viewport_, &GlViewport::hoverChanged, this,
            [this](double x, double y, double z, bool ok) {
              coord_label_->setText(ok ? QString("地面坐标 X=%1  Y=%2  Z=%3 m")
                                             .arg(x, 0, 'f', 2)
                                             .arg(y, 0, 'f', 2)
                                             .arg(z, 0, 'f', 2)
                                       : QString("3D 视角"));
            });
    connect(
        viewport_, &GlViewport::measureUpdated, this,
        [this](const QString& text) { statusBar()->showMessage(text, 5000); });

    auto* timer = new QTimer(this);
    connect(timer, &QTimer::timeout, this, &RvizWindow::pollSnapshot);
    timer->start(60);
  }

  void RvizWindow::buildMenusAndToolbars() {
    auto* tb = addToolBar("RViz Tools");
    tb->setMovable(false);
    auto* tools = new QActionGroup(this);
    act_interact_ = tb->addAction("↖ 交互 (Esc)");
    act_interact_->setCheckable(true);
    act_interact_->setChecked(true);
    act_interact_->setShortcut(Qt::Key_Escape);
    tools->addAction(act_interact_);

    act_goal_ = tb->addAction("🎯 2D Nav Goal (G)");
    act_goal_->setCheckable(true);
    act_goal_->setShortcut(Qt::Key_G);
    tools->addAction(act_goal_);

    act_measure_ = tb->addAction("📏 测距 (M)");
    act_measure_->setCheckable(true);
    act_measure_->setShortcut(Qt::Key_M);
    tools->addAction(act_measure_);

    connect(act_interact_, &QAction::triggered, this,
            [this] { viewport_->setToolMode(ToolMode::kInteract); });
    connect(act_goal_, &QAction::triggered, this,
            [this] { viewport_->setToolMode(ToolMode::kGoal); });
    connect(act_measure_, &QAction::triggered, this,
            [this] { viewport_->setToolMode(ToolMode::kMeasure); });

    tb->addSeparator();
    auto* act_iso = tb->addAction("3D 轨道");
    auto* act_top = tb->addAction("2D 俯视");
    act_follow_ = tb->addAction("跟随车体 (F)");
    act_follow_->setCheckable(true);
    act_follow_->setShortcut(Qt::Key_F);
    auto* act_reset = tb->addAction("重置视角 (R)");
    act_reset->setShortcut(Qt::Key_R);
    auto* act_fit = tb->addAction("适应地图");
    connect(act_iso, &QAction::triggered, this,
            [this] { viewport_->setTopDown(false); });
    connect(act_top, &QAction::triggered, this,
            [this] { viewport_->setTopDown(true); });
    connect(act_follow_, &QAction::toggled, this,
            [this](bool on) { viewport_->setFollowRobot(on); });
    connect(act_reset, &QAction::triggered, this,
            [this] { viewport_->resetCamera(); });
    connect(act_fit, &QAction::triggered, this,
            [this] { viewport_->fitMap(); });

    tb->addSeparator();
    act_pause_ = tb->addAction("暂停 (Space)");
    act_pause_->setCheckable(true);
    act_pause_->setShortcut(Qt::Key_Space);
    connect(act_pause_, &QAction::toggled, this, [this](bool on) {
      paused_ = on;
      act_pause_->setText(on ? "恢复 (Space)" : "暂停 (Space)");
    });
    auto* act_cancel = tb->addAction("🛑 取消并停车");
    connect(act_cancel, &QAction::triggered, this,
            [this] { sendGoal(0, 0, 0, 0, "cancel"); });
    tb->addSeparator();
    auto* act_normal = tb->addAction("常规");
    auto* act_spin = tb->addAction("小陀螺");
    spin_rate_ = new QDoubleSpinBox(this);
    spin_rate_->setRange(-20.0, 20.0);
    spin_rate_->setSingleStep(0.5);
    spin_rate_->setValue(4.0);
    spin_rate_->setSuffix(" rad/s");
    tb->addWidget(spin_rate_);
    connect(act_normal, &QAction::triggered, this,
            [this] { sendMotion("normal"); });
    connect(act_spin, &QAction::triggered, this,
            [this] { sendMotion("spin"); });

    status_badge_ = new QLabel("等待快照", this);
    pose_label_ = new QLabel("位姿 —", this);
    planning_label_ = new QLabel("规划 —", this);
    obstacle_label_ = new QLabel("动态障碍 0", this);
    coord_label_ = new QLabel("3D 视角", this);
    statusBar()->addPermanentWidget(coord_label_);
    statusBar()->addPermanentWidget(pose_label_);
    statusBar()->addPermanentWidget(planning_label_);
    statusBar()->addPermanentWidget(obstacle_label_);
    statusBar()->addPermanentWidget(status_badge_);
  }

  void RvizWindow::buildDocks() {
    auto* left = new QDockWidget("Displays / 图层树", this);
    left->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);
    auto* left_body = new QWidget(left);
    auto* left_layout = new QVBoxLayout(left_body);
    left_layout->setContentsMargins(6, 6, 6, 6);

    display_tree_ = new QTreeWidget(left_body);
    display_tree_->setColumnCount(2);
    display_tree_->setHeaderLabels({"图层", "状态"});
    display_tree_->header()->setSectionResizeMode(0, QHeaderView::Stretch);
    display_tree_->header()->setSectionResizeMode(
        1, QHeaderView::ResizeToContents);
    const std::vector<std::pair<QString, QString>> items = {
        {     "grid",     "地面网格 & 坐标原点"},
        {      "map",  "点云地图 (Z高度 Turbo)"},
        {     "scan",            "实时配准扫描"},
        {"mdetector",     "M-Detector 运动前景"},
        {"obstacles", "动态障碍航迹 & 速度矢量"},
        {"occupancy",            "三维占据体素"},
        {  "surface",          "可通行地形表面"},
        {     "esdf",         "ESDF 距离场切片"},
        {   "global",                "全局路径"},
        {    "local",                "局部轨迹"},
        {    "trail",            "历史行驶轨迹"},
        {    "robot",            "车体三维包络"},
        {       "tf",             "TF 坐标系树"},
        {     "goal",              "目标点标记"},
    };
    for (const auto& [key, label] : items) {
      auto* item = new QTreeWidgetItem(display_tree_);
      item->setText(0, label);
      item->setText(1, "—");
      item->setData(0, Qt::UserRole, key);
      item->setCheckState(0, Qt::Checked);
    }
    connect(display_tree_, &QTreeWidget::itemChanged, this,
            &RvizWindow::syncLayersFromTree);
    left_layout->addWidget(display_tree_);

    auto* ps_row = new QHBoxLayout();
    ps_row->addWidget(new QLabel("点大小", left_body));
    point_size_ = new QSlider(Qt::Horizontal, left_body);
    point_size_->setRange(1, 8);
    point_size_->setValue(3);
    connect(point_size_, &QSlider::valueChanged, this,
            &RvizWindow::syncLayersFromTree);
    ps_row->addWidget(point_size_);
    left_layout->addLayout(ps_row);
    left->setWidget(left_body);
    addDockWidget(Qt::LeftDockWidgetArea, left);

    auto* bottom = new QDockWidget("模块运行结果 / Module Events", this);
    bottom->setAllowedAreas(Qt::BottomDockWidgetArea);
    console_ = new QPlainTextEdit(bottom);
    console_->setReadOnly(true);
    console_->setMaximumBlockCount(300);
    console_->setPlaceholderText(
        "等待仿真或导航模块的执行结果（完整 DEBUG 日志已同步落盘至 "
        "run/logs/）...");
    bottom->setWidget(console_);
    addDockWidget(Qt::BottomDockWidgetArea, bottom);
    resizeDocks({left}, {275}, Qt::Horizontal);
    resizeDocks({bottom}, {150}, Qt::Vertical);
  }

  void RvizWindow::applyDarkTheme() {
    setStyleSheet(R"(
      QMainWindow, QWidget { background: #13171e; color: #e2e8f0; font-size: 12px; }
      QToolBar { background: #171c25; border-bottom: 1px solid #262f3e; spacing: 4px; padding: 3px; }
      QToolButton { background: #202734; border: 1px solid #303a4b; border-radius: 3px; padding: 4px 8px; color: #dce5f0; }
      QToolButton:hover { background: #293242; }
      QToolButton:checked { background: #15394d; border-color: #38bdf8; color: #7dd3fc; }
      QDockWidget::title { background: #1a202b; padding: 5px 8px; font-weight: 600; color: #cbd5e1; }
      QTreeWidget, QPlainTextEdit { background: #0e1218; border: 1px solid #242c39; color: #dce5f0; }
      QHeaderView::section { background: #1a202b; color: #94a3b8; border: none; padding: 3px 6px; }
      QStatusBar { background: #12161d; border-top: 1px solid #242c39; color: #94a3b8; }
      QDoubleSpinBox { background: #0e1218; border: 1px solid #303a4b; border-radius: 3px; padding: 2px 5px; color: #e2e8f0; }
    )");
  }

  void RvizWindow::syncLayersFromTree() {
    ViewerLayers l;
    l.point_size = static_cast<float>(point_size_->value());
    for (int i = 0; i < display_tree_->topLevelItemCount(); ++i) {
      const auto* it = display_tree_->topLevelItem(i);
      const QString key = it->data(0, Qt::UserRole).toString();
      const bool on = it->checkState(0) == Qt::Checked;
      if (key == "grid") {
        l.grid = on;
      } else if (key == "map") {
        l.map = on;
      } else if (key == "scan") {
        l.scan = on;
      } else if (key == "mdetector") {
        l.m_detector = on;
      } else if (key == "obstacles") {
        l.dynamic_obstacles = on;
      } else if (key == "occupancy") {
        l.occupancy = on;
      } else if (key == "surface") {
        l.surface = on;
      } else if (key == "esdf") {
        l.esdf = on;
      } else if (key == "global") {
        l.global_route = on;
      } else if (key == "local") {
        l.local_trajectory = on;
      } else if (key == "trail") {
        l.trail = on;
      } else if (key == "robot") {
        l.robot_box = on;
      } else if (key == "tf") {
        l.tf_frames = on;
      } else if (key == "goal") {
        l.goal_marker = on;
      }
    }
    viewport_->setLayers(l);
  }

  void RvizWindow::pollSnapshot() {
    if (qt_stopping || (stop_requested_ && stop_requested_())) {
      close();
      return;
    }
    if (paused_) {
      return;
    }
    try {
      ViewerFrame frame;
      if (!loadSnapshotFile(snapshot_, frame)) {
        status_badge_->setText("等待快照");
        return;
      }
      if (frame.published_ms == last_published_ms_) {
        return;
      }
      last_published_ms_ = frame.published_ms;
      last_session_ = frame.session;
      last_frame_id_ = frame.state_frame;
      last_accepts_goals_ = frame.accepts_goals;
      last_state_status_ = frame.state_status;
      viewport_->setFrame(frame);
      updateTelemetry(frame);
      updateConsole(frame);
    } catch (const std::exception&) {
      status_badge_->setText("快照解析中");
    }
  }

  void RvizWindow::updateTelemetry(const ViewerFrame& frame) {
    static constexpr const char* kStates[] = {"初始化", "正常跟踪", "定位退化",
                                              "定位丢失"};
    static constexpr const char* kPlans[] = {"未就绪", "可用", "已到达",
                                             "不可达", "不安全"};
    const char* loc = (frame.state_status >= 0 && frame.state_status < 4)
                        ? kStates[frame.state_status]
                        : "未知";
    const double yaw_deg =
        std::atan2(
            2.0
                * (frame.orientation.w() * frame.orientation.z()
                   + frame.orientation.x() * frame.orientation.y()),
            1.0
                - 2.0
                      * (frame.orientation.y() * frame.orientation.y()
                         + frame.orientation.z() * frame.orientation.z()))
        * 180.0 / 3.14159265358979323846;
    status_badge_->setText(frame.stale ? "数据已过期"
                                       : QString("实时 · %1").arg(loc));
    pose_label_->setText(QString("XYZ=(%1, %2, %3) Yaw=%4° V=%5 m/s")
                             .arg(frame.position.x(), 0, 'f', 2)
                             .arg(frame.position.y(), 0, 'f', 2)
                             .arg(frame.position.z(), 0, 'f', 2)
                             .arg(yaw_deg, 0, 'f', 1)
                             .arg(frame.velocity.norm(), 0, 'f', 2));
    const char* gp = (frame.global_status >= 0 && frame.global_status < 5)
                       ? kPlans[frame.global_status]
                       : "—";
    const char* lp = (frame.local_status >= 0 && frame.local_status < 5)
                       ? kPlans[frame.local_status]
                       : "—";
    planning_label_->setText(QString("规划: %1 / %2").arg(gp).arg(lp));
    obstacle_label_->setText(QString("动态障碍: %1 | 动点: %2")
                                 .arg(frame.dynamic_obstacles.size())
                                 .arg(frame.m_detector_points.size()));

    display_tree_->blockSignals(true);
    for (int i = 0; i < display_tree_->topLevelItemCount(); ++i) {
      auto* it = display_tree_->topLevelItem(i);
      const QString key = it->data(0, Qt::UserRole).toString();
      if (key == "map") {
        it->setText(1, QString::number(frame.map_points.size()));
      } else if (key == "scan") {
        it->setText(1, QString::number(frame.scan_points.size()));
      } else if (key == "mdetector") {
        it->setText(1, QString::number(frame.m_detector_points.size()));
      } else if (key == "obstacles") {
        it->setText(1, QString("%1 航迹").arg(frame.dynamic_obstacles.size()));
      } else if (key == "occupancy") {
        it->setText(1, QString::number(frame.occupancy_points.size()));
      } else if (key == "surface") {
        it->setText(1, QString::number(frame.surface_points.size()));
      } else if (key == "esdf") {
        it->setText(1, QString::number(frame.esdf_points.size()));
      } else if (key == "global") {
        it->setText(1, QString::number(frame.global_route.size()));
      } else if (key == "local") {
        it->setText(1, QString::number(frame.local_trajectory.size()));
      } else if (key == "tf") {
        it->setText(1, QString::number(frame.frames.size()));
      }
    }
    display_tree_->blockSignals(false);
  }

  void RvizWindow::updateConsole(const ViewerFrame& frame) {
    if (frame.events.empty()) {
      return;
    }
    QString text;
    for (const auto& ev : frame.events) {
      text += QString("[%1] [%2] %3\n")
                  .arg(QString::fromStdString(ev.level))
                  .arg(QString::fromStdString(ev.component))
                  .arg(QString::fromStdString(ev.message));
    }
    if (console_->toPlainText() != text) {
      console_->setPlainText(text);
      console_->moveCursor(QTextCursor::End);
    }
  }

  void RvizWindow::sendGoal(double x, double y, double z, double yaw_rad,
                            const char* action) {
    if (!last_accepts_goals_ || last_state_status_ != 1
        || last_session_.empty()) {
      statusBar()->showMessage(
          "目标未发送：需要新鲜正常定位且处于自主导航/仿真模式", 4000);
      return;
    }
    const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                            std::chrono::system_clock::now().time_since_epoch())
                            .count();
    const auto now_ms = now_ns / 1000000;
    last_goal_id_ = std::max(now_ns, last_goal_id_ + 1);
    std::ostringstream out;
    out << std::setprecision(10) << "{\"version\":1,\"task_id\":\""
        << last_goal_id_ << "\",\"action\":\"" << action << "\",\"x\":" << x
        << ",\"y\":" << y << ",\"z\":" << z << ",\"yaw\":" << yaw_rad
        << ",\"frame\":" << last_frame_id_ << ",\"session\":\"" << last_session_
        << "\",\"issued_ms\":" << now_ms
        << ",\"expires_ms\":" << now_ms + 300000 << "}\n";
    if (writeAtomicJson(snapshot_.string() + ".goal.json", out.str())) {
      statusBar()->showMessage(
          std::string(action) == "cancel"
              ? QString("已发送取消停车指令 (#%1)").arg(last_goal_id_)
              : QString("已发送 2D Nav Goal (%1, %2) Yaw=%3°")
                    .arg(x, 0, 'f', 2)
                    .arg(y, 0, 'f', 2)
                    .arg(yaw_rad * 180.0 / 3.14159265358979323846, 0, 'f', 1),
          4000);
    }
  }

  void RvizWindow::sendMotion(const char* mode) {
    if (!last_accepts_goals_ || last_state_status_ != 1
        || last_session_.empty()) {
      statusBar()->showMessage("模式未切换：需要新鲜正常定位且处于自主模式",
                               4000);
      return;
    }
    const double rate = std::string(mode) == "spin" ? spin_rate_->value() : 0.0;
    const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                            std::chrono::system_clock::now().time_since_epoch())
                            .count();
    const auto now_ms = now_ns / 1000000;
    last_goal_id_ = std::max(now_ns, last_goal_id_ + 1);
    std::ostringstream out;
    out << "{\"version\":1,\"request_id\":\"" << last_goal_id_
        << "\",\"session\":\"" << last_session_
        << "\",\"frame\":" << last_frame_id_ << ",\"issued_ms\":" << now_ms
        << ",\"expires_ms\":" << now_ms + 300000 << ",\"mode\":\"" << mode
        << "\",\"spin_rate_rps\":" << rate << "}\n";
    if (writeAtomicJson(snapshot_.string() + ".motion.json", out.str())) {
      statusBar()->showMessage(QString("已切换运动模式: %1 (%2 rad/s)")
                                   .arg(mode)
                                   .arg(rate, 0, 'f', 1),
                               3500);
    }
  }

  bool viewerInterrupted() noexcept {
    return qt_stopping != 0;
  }

  int runViewer(const std::filesystem::path& snapshot,
                const std::function<bool()>& stop_requested) {
    qt_stopping = 0;
    const auto old_int = std::signal(SIGINT, onQtSignal);
    const auto old_term = std::signal(SIGTERM, onQtSignal);
    int argc = 1;
    char app_name[] = "pure_nav_rviz";
    char* argv[] = {app_name, nullptr};
    QApplication app(argc, argv);
    RvizWindow window(snapshot, stop_requested);
    window.show();
    const int rc = app.exec();
    std::signal(SIGINT, old_int);
    std::signal(SIGTERM, old_term);
    return rc;
  }
}  // namespace pure::ui
