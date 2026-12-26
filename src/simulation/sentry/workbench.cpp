#include <QApplication>
#include <QCommandLineParser>
#include <QElapsedTimer>
#include <QFileInfo>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QPainter>
#include <QProcess>
#include <QSet>
#include <QTimer>
#include <QWidget>
#include <cmath>
#include <iostream>
#include <stdexcept>

#include "camera.hpp"

namespace pure::simulation::sentry {
  namespace {
    constexpr int kWidth = 1368, kHeight = 720, kSplit = 768;
    const QColor ink("#111923"), panel("#182431"), muted("#93a8ba"),
        sky("#57caff"), green("#61edb5"), gold("#ffbd57"), white("#f3f7fb");
    const QRectF mapBox(796, 107, 544, 544. * Field::height / Field::width);
    const QRectF pauseBox(796, 641, 126, 48), stopBox(935, 641, 126, 48),
        resetBox(1074, 641, 126, 48), viewBox(1213, 641, 127, 48);

    QString number(double x, int digits = 2) {
      return QString::number(std::abs(x) < .5 * std::pow(.1, digits) ? 0. : x,
                             'f', digits);
    }
    void label(QPainter& painter, int x, int baseline, const QString& text,
               int px, QColor tint = white, bool bold = false) {
      QFont font("Noto Sans CJK SC");
      font.setPixelSize(px);
      font.setBold(bold);
      painter.setFont(font);
      painter.setPen(tint);
      painter.drawText(x, baseline, text);
    }
    QPointF screen(Point p) {
      const double scale = mapBox.width() / (Field::width * Field::cell);
      return mapBox.center() + QPointF(p.x(), -p.y()) * scale;
    }
    Point target(QPointF pixel) {
      const QPointF local = (pixel - mapBox.center())
                          * (Field::width * Field::cell / mapBox.width());
      return {local.x(), -local.y()};
    }
    QString status(const Course& sim) {
      if (sim.estimating && !sim.tracking) {
        return sim.estimates ? "定位中断 · 制动" : "定位初始化";
      }
      if (sim.rejected) {
        return "目标不可达";
      }
      switch (sim.phase) {
        case Phase::kBraking:
          return "制动对齐";
        case Phase::kFolding:
          return "收拢云台";
        case Phase::kPassage:
          return sim.route.empty() && !sim.manual_active ? "梁下保持"
                                                         : "低姿通行";
        case Phase::kUnfolding:
          return "展开云台";
        case Phase::kSpin:
          if (sim.manual_active) {
            return "手动接管";
          }
          if (sim.arrived) {
            return "已到达";
          }
          return sim.route.empty() ? "待命"
               : sim.spin          ? "自旋跟踪"
                                   : "路径跟踪";
      }
      return {};
    }

    QImage floorPlan(const Field& field) {
      QImage map(Field::width, Field::height, QImage::Format_RGB32);
      for (int y = 0; y < Field::height; ++y) {
        for (int x = 0; x < Field::width; ++x) {
          int i = y * Field::width + x;
          QRgb c = qRgb(231, 237, 237);
          switch (field.surface[i]) {
            case Field::kWall:
              c = qRgb(47, 59, 70);
              break;
            case Field::kDeck:
              c = qRgb(255, 255, 252);
              break;
            case Field::kBeam:
              c = gold.rgb();
              break;
            default:
              break;
          }
          if (field.surface[i] != Field::kWall && field.costs[i]) {
            c = qRgb(199, 210, 214);
          }
          map.setPixel(x, Field::height - 1 - y, c);
        }
      }
      return map;
    }

    void drawMap(QPainter& p, const Course& sim, const QImage& map,
                 bool cloud) {
      p.save();
      p.setClipRect(mapBox);
      p.drawImage(mapBox, map);
      p.setPen(QPen(QColor(63, 83, 95, 25), 1));
      for (int i = -12; i <= 12; i += 2) {
        p.drawLine(screen({double(i), -8}), screen({double(i), 8}));
        p.drawLine(screen({-14, double(i)}), screen({14, double(i)}));
      }
      if (cloud) {
        p.setRenderHint(QPainter::Antialiasing, false);
        for (const auto& hit : sim.points) {
          p.setPen(QPen(hit.z() > .32 ? QColor(30, 67, 223, 190)
                                      : QColor(0, 157, 217, 123),
                        1.6));
          p.drawPoint(screen(hit.head<2>()));
        }
        p.setRenderHint(QPainter::Antialiasing);
      }
      auto line = [&](const auto& points, const QColor& color, double width) {
        QPolygonF path;
        path.reserve(points.size());
        for (const auto& point : points) {
          path << screen(point);
        }
        p.setPen(
            QPen(color, width, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        p.drawPolyline(path);
      };
      line(sim.trail, QColor("#1f5ae1"), 2.4);
      if (!sim.route.empty()) {
        line(sim.route, QColor("#09604c"), 5);
        line(sim.route, green, 2.6);
        p.setPen(QPen(ink, 1.8));
        p.setBrush(green);
        p.drawEllipse(screen(sim.route.back()), 6, 6);
      }
      if (sim.touring) {
        for (int i = sim.reached + 1; i < int(sim.stops.size()); ++i) {
          p.setPen(QPen(QColor("#a16a26"), 1.8));
          p.setBrush(gold);
          p.drawEllipse(screen(sim.stops[i]), 4, 4);
        }
      }
      const QPointF car = screen(sim.estimate);
      p.setPen(QPen(white, 2));
      p.setBrush(ink);
      p.drawEllipse(car, 8, 8);
      const auto vec = [](double a) {
        return QPointF(std::cos(a), -std::sin(a));
      };
      p.setPen(QPen(QColor("#e64055"), 3, Qt::SolidLine, Qt::RoundCap));
      p.drawLine(car, car + vec(sim.sensor_heading) * 21);
      p.setPen(QPen(sky, 3, Qt::SolidLine, Qt::RoundCap));
      p.drawLine(car, car + vec(sim.yaw()) * 8);
      p.restore();
    }

    void button(QPainter& p, QRectF r, QString caption, QColor tint = panel) {
      p.setPen(Qt::NoPen);
      p.setBrush(tint);
      p.drawRoundedRect(r, 7, 7);
      label(p, r.x() + 17, r.y() + 30, caption, 15, tint == green ? ink : white,
            true);
    }

    // 同一套绘制供实时窗口和录像共用，状态、轨迹与三维画面共用仿真时钟。
    QImage compose(Course& sim, Camera& camera, const QImage& map, bool paused,
                   bool cloud) {
      QImage image(kWidth, kHeight, QImage::Format_RGB32);
      image.fill(ink);
      QPainter p(&image);
      p.setRenderHint(QPainter::Antialiasing);
      p.drawImage(0, 0, camera.image());
      QLinearGradient shade(0, 0, 0, kHeight);
      shade.setColorAt(0, QColor(8, 16, 24, 200));
      shade.setColorAt(.18, Qt::transparent);
      shade.setColorAt(.78, Qt::transparent);
      shade.setColorAt(1, QColor(8, 16, 24, 225));
      p.fillRect(0, 0, kSplit, kHeight, shade);
      p.fillRect(30, 30, 5, 37, green);
      label(p, 48, 45, "PURE NAV    /    SENTRY  07", 19, white, true);
      label(p, 48, 68, "RMUC 2027   ·   MuJoCo 训练场", 14);
      label(p, 615, 46,
            camera.overhead    ? "全场俯视"
            : camera.automatic ? "跟车视角"
                               : "自由视角",
            16, white, true);
      label(p, 615, 69, number(sim.data()->time, 1) + " s", 15);
      label(p, 30, 651, paused ? "已暂停" : status(sim), 31, white, true);
      label(p, 30, 688,
            "WASD  平移     Q / E  旋转     空格  刹停     F  跟车     G  自旋 "
            "    L  点云",
            15);
      const QString task = sim.touring ? QString("自动巡航    %1 / %2")
                                             .arg(sim.reached + 1)
                                             .arg(sim.stops.size())
                         : sim.manual_active  ? "手动驾驶"
                         : !sim.route.empty() ? "单点导航"
                         : sim.arrived        ? "任务完成"
                                              : "等待指令";
      label(p, 796, 49, "导航监视", 25, white, true);
      label(
          p, 1020, 46,
          sim.estimating
              ? "A*   /   Point-LIO   ·   "
                    + (sim.tracking
                           ? "定位误差 " + number(100 * sim.residual, 1) + " cm"
                           : QString("等待定位"))
              : QString("A*   /   仿真真值定位"),
          16, muted);
      label(p, 796, 88, "点击地图下发目标", 15, muted);
      label(p, 1180, 88, task, 16, green, true);
      drawMap(p, sim, map, cloud);
      int x = 798;
      for (const auto& key : std::array<std::pair<QColor, QString>, 5>{
               {{green, "规划路径"},
                {QColor("#5384ff"), "行驶轨迹"},
                {sky, cloud ? "雷达点云" : "点云已关"},
                {gold, "限高梁"},
                {QColor("#ff6376"), "云台方向"}}
      }) {
        p.fillRect(x, 422, 10, 10, key.first);
        label(p, x + 18, 433, key.second, 14, muted);
        x += 112;
      }
      p.fillRect(796, 452, 544, 1, panel);
      auto value = [&](int left, QString name, QString reading, QString unit) {
        label(p, left, 483, name, 15, muted);
        label(p, left, 519, reading, 26, white, true);
        label(p, left + 79, 517, unit, 14, muted);
      };
      value(797, "底盘速度", number(sim.velocity().norm()), "m/s");
      value(973, "自旋角速度", number(sim.data()->qvel[5]), "rad/s");
      value(1165, "累计里程", number(sim.travelled, 1), "m");
      label(p, 797, 562, "云台收拢", 15, muted);
      p.fillRect(889, 551, 202, 9, QColor("#324354"));
      p.fillRect(889, 551, qRound(202 * sim.fold()), 9, gold);
      label(p, 1107, 562, number(sim.fold() * 100, 0) + "%", 15, gold, true);
      label(p, 1190, 562, QString("通过横梁    %1 次").arg(sim.crossings), 15,
            muted);
      label(p, 797, 607,
            QString("X   %1 m      Y   %2 m")
                .arg(number(sim.estimate.x()), number(sim.estimate.y())),
            15, muted);
      label(p, 1050, 607, QString("回波   %1").arg(sim.points.size()), 15, sky);
      label(p, 1190, 607, QString("障碍接触    %1").arg(sim.contacts), 15,
            sim.contacts ? gold : green);
      button(p, pauseBox, paused ? "继续      P" : "暂停      P", green);
      button(p, stopBox, "取消    Esc");
      button(p, resetBox, "重跑      R");
      button(p, viewBox, camera.overhead ? "跟车      V" : "全场      V");
      p.end();
      return image;
    }

    class Workbench final : public QWidget {
    public:
      explicit Workbench(bool use_lio)
          : sim_(use_lio), camera_(sim_), map_(floorPlan(sim_.field)) {
        setWindowTitle("Pure Nav  /  RMUC 2027 哨兵仿真");
        resize(kWidth, kHeight);
        setMinimumSize(912, 480);
        connect(&timer_, &QTimer::timeout, this, [this] { tick(); });
        elapsed_.start();
        timer_.start(16);
      }

    private:
      Course sim_;
      Camera camera_;
      QImage map_;
      QTimer timer_;
      QElapsedTimer elapsed_;
      QSet<int> keys_;
      QPoint drag_;
      int pending_ms_{};
      bool paused_{}, cloud_{true};

      void tick() {
        int ms = int(elapsed_.restart());
        if (paused_) {
          return;
        }
        // 慢显卡按固定的物理步长补帧，上限避免窗口阻塞后无限追赶。
        pending_ms_ += std::min(ms, 160);
        if (pending_ms_ < 20) {
          return;
        }
        Point input(keys_.contains(Qt::Key_D) - keys_.contains(Qt::Key_A),
                    keys_.contains(Qt::Key_W) - keys_.contains(Qt::Key_S));
        double turn = keys_.contains(Qt::Key_Q) - keys_.contains(Qt::Key_E);
        while (pending_ms_ >= 20) {
          sim_.advance(input.normalized() * 1.5, turn * 3.);
          camera_.advance();
          pending_ms_ -= 20;
        }
        update();
      }
      void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::SmoothPixmapTransform);
        p.drawImage(rect(), compose(sim_, camera_, map_, paused_, cloud_));
      }
      void action(int key) {
        switch (key) {
          case Qt::Key_P:
            paused_ = !paused_;
            keys_.clear();
            break;
          case Qt::Key_Escape:
          case Qt::Key_Space:
            keys_.clear();
            sim_.cancel();
            break;
          case Qt::Key_R:
            keys_.clear();
            sim_.reset();
            pending_ms_ = 0;
            camera_.follow();
            paused_ = false;
            break;
          case Qt::Key_V:
            camera_.overhead = !camera_.overhead;
            break;
          case Qt::Key_F:
            camera_.follow();
            break;
          case Qt::Key_G:
            sim_.spin = !sim_.spin;
            break;
          case Qt::Key_L:
            cloud_ = !cloud_;
            break;
          default:
            if (!paused_) {
              keys_.insert(key);
            }
        }
        update();
      }
      void keyPressEvent(QKeyEvent* event) override {
        if (!event->isAutoRepeat()) {
          action(event->key());
        }
      }
      void keyReleaseEvent(QKeyEvent* event) override {
        if (!event->isAutoRepeat()) {
          keys_.remove(event->key());
        }
      }
      void focusOutEvent(QFocusEvent*) override {
        keys_.clear();
      }
      void mousePressEvent(QMouseEvent* event) override {
        QPointF pos(event->x() * double(kWidth) / width(),
                    event->y() * double(kHeight) / height());
        if (pos.x() < kSplit) {
          drag_ = event->pos();
        } else if (mapBox.contains(pos)) {
          keys_.clear();
          sim_.navigate(target(pos));
          update();
        } else if (pauseBox.contains(pos)) {
          action(Qt::Key_P);
        } else if (stopBox.contains(pos)) {
          action(Qt::Key_Escape);
        } else if (resetBox.contains(pos)) {
          action(Qt::Key_R);
        } else if (viewBox.contains(pos)) {
          action(Qt::Key_V);
        }
      }
      void mouseMoveEvent(QMouseEvent* event) override {
        if (!drag_.isNull()) {
          QPoint delta = event->pos() - drag_;
          drag_ = event->pos();
          camera_.automatic = camera_.overhead = false;
          camera_.azimuth -= delta.x() * .4;
          camera_.elevation = std::clamp(camera_.elevation - delta.y() * .3,
                                         -88., -10.);
          update();
        }
      }
      void mouseReleaseEvent(QMouseEvent*) override {
        drag_ = {};
      }
      void wheelEvent(QWheelEvent* event) override {
        camera_.overhead = false;
        camera_.distance = std::clamp(
            camera_.distance * std::pow(.9, event->angleDelta().y() / 120.),
            1.4, 16.);
        update();
      }
    };

    void exportRun(const QString& path, double seconds, bool photo,
                   bool use_lio, const QString& record) {
      Course sim(use_lio);
      sim.record(record.toStdString());
      Camera camera(sim);
      const QImage map = floorPlan(sim.field);
      QProcess encoder;
      if (!photo) {
        encoder.setProcessChannelMode(QProcess::ForwardedChannels);
        encoder.start("ffmpeg",
                      {"-loglevel", "error",         "-n",        "-f",
                       "rawvideo",  "-pixel_format", "bgra",      "-video_size",
                       "1368x720",  "-framerate",    "25",        "-i",
                       "pipe:0",    "-an",           "-c:v",      "libx264",
                       "-preset",   "veryfast",      "-crf",      "18",
                       "-pix_fmt",  "yuv420p",       "-movflags", "+faststart",
                       path});
        if (!encoder.waitForStarted()) {
          throw std::runtime_error("cannot start ffmpeg");
        }
      }
      const int ticks = qRound(seconds * 50);
      for (int i = 0; i <= ticks; ++i) {
        if (i > 0) {
          sim.advance();
          camera.advance();
        }

        if (photo ? i != ticks : (i % 2 != 0 || i == ticks)) {
          continue;
        }
        const QImage frame = compose(sim, camera, map, false, true);
        if (photo) {
          if (!frame.save(path)) {
            throw std::runtime_error("cannot save image");
          }
        } else {
          auto size = frame.sizeInBytes();
          if (encoder.write(reinterpret_cast<const char*>(frame.constBits()),
                            size)
              != size) {
            throw std::runtime_error("video write failed");
          }
          while (encoder.bytesToWrite() > size) {
            if (!encoder.waitForBytesWritten()) {
              throw std::runtime_error("ffmpeg stopped accepting frames");
            }
          }
        }
      }
      if (!photo) {
        encoder.closeWriteChannel();
        if (!encoder.waitForFinished(60000)
            || encoder.exitStatus() != QProcess::NormalExit
            || encoder.exitCode() != 0) {
          throw std::runtime_error("video encoding failed");
        }
      }
      sim.finishRecording();
      std::cout << "lio_frames=" << sim.estimates
                << " max_error_m=" << sim.worst << " gap_m=" << sim.min_gap
                << " ";
      std::cout << "t=" << sim.data()->time << " distance_m=" << sim.travelled
                << " reached=" << sim.reached << " crossings=" << sim.crossings
                << " contacts=" << sim.contacts
                << " points=" << sim.points.size() << '\n';
    }
  }  // namespace
}  // namespace pure::simulation::sentry

int main(int argc, char** argv) {
  using namespace pure::simulation::sentry;
  const bool exporting = std::any_of(argv + 1, argv + argc,
                                     [](const char* arg) {
                                       const std::string flag(arg);
                                       return flag == "--help" || flag == "-h"
                                           || flag.rfind("--snapshot", 0) == 0
                                           || flag.rfind("--video", 0) == 0;
                                     });
  if (exporting) {
    qputenv("QT_QPA_PLATFORM", "offscreen");
  }
  QApplication app(argc, argv);
  QCommandLineParser args;
  args.setApplicationDescription("RMUC 2027 哨兵仿真。无参数启动交互窗口。");
  args.addHelpOption();
  args.addOption({"video", "以 25 fps 导出巡航录像", "mp4"});
  args.addOption({"snapshot", "保存指定时刻的画面", "png"});
  args.addOption({"seconds", "仿真秒数，范围 0.04 至 300", "seconds", "43"});
  args.addOption({"truth", "用真值定位做对照，默认使用 Point-LIO"});
  args.addOption({"record", "导出时同步保存 Point-LIO 调试 MCAP", "dir"});
  args.process(app);
  const bool use_lio = !args.isSet("truth");
  try {
    if (!args.positionalArguments().isEmpty()
        || ((args.isSet("seconds") || args.isSet("record")) && !exporting)) {
      throw std::invalid_argument("请用 --help 查看启动参数");
    }
    if (args.isSet("snapshot") || args.isSet("video")) {
      const bool photo = args.isSet("snapshot");
      const QString path = args.value(photo ? "snapshot" : "video");
      double seconds = args.value("seconds").toDouble();
      if (path.isEmpty() || QFileInfo::exists(path)
          || (photo && args.isSet("video")) || !std::isfinite(seconds)
          || seconds < .04 || seconds > 300) {
        throw std::invalid_argument("请指定单个新输出文件及有效时长");
      }
      exportRun(QFileInfo(path).absoluteFilePath(), seconds, photo, use_lio,
                args.value("record"));
      return 0;
    }
    Workbench window(use_lio);
    window.show();
    return app.exec();
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
