#pragma once

#include <QOpenGLWidget>
#include <QPoint>
#include <QString>
#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "data/type_alias.hpp"

namespace pure::ui {
  /** @brief 供本地 Qt5 OpenGL 视口消费的不可变调试快照帧。 */
  struct ViewerFrame {
    struct Obstacle {
      std::uint64_t id{0};
      core::Vec3d position{core::Vec3d::Zero()};
      core::Vec3d velocity{core::Vec3d::Zero()};
      double radius_m{0.35};
      std::string source;
    };
    struct FramePose {
      std::string name;
      core::Vec3d position{core::Vec3d::Zero()};
      core::Quaterniond orientation{core::Quaterniond::Identity()};
    };
    struct EventRow {
      std::int64_t timestamp_ms{0};
      std::string level;
      std::string component;
      std::string message;
    };

    bool valid{false};
    bool stale{true};
    bool accepts_goals{false};
    std::int64_t published_ms{0};
    double state_age_ms{0.0};
    int state_status{0};
    int state_frame{0};
    std::string session;
    std::string sequence;
    core::Vec3d position{core::Vec3d::Zero()};
    core::Quaterniond orientation{core::Quaterniond::Identity()};
    core::Vec3d velocity{core::Vec3d::Zero()};
    double robot_length_m{0.62};
    double robot_width_m{0.62};
    double robot_height_m{0.48};
    int global_status{0};
    int local_status{0};
    bool recovering{false};
    int goal_task{0};
    std::string goal_status;
    core::Vec3d goal_target{core::Vec3d::Zero()};
    std::vector<core::Vec3d> map_points;
    std::vector<core::Vec3d> scan_points;
    std::vector<core::Vec3d> m_detector_points;
    double occupancy_resolution_m{0.1};
    std::vector<core::Vec3d> occupancy_points;
    double surface_resolution_m{0.2};
    std::vector<core::Vec3d> surface_points;
    std::vector<int> surface_types;
    std::vector<core::Vec3d> esdf_points;
    std::vector<double> esdf_distances;
    std::vector<core::Vec3d> global_route;
    std::vector<core::Vec3d> local_trajectory;
    std::vector<Obstacle> dynamic_obstacles;
    std::vector<FramePose> frames;
    std::vector<EventRow> events;
  };

  /** @brief RViz 风格图层开关配置。 */
  struct ViewerLayers {
    bool grid{true};
    bool map{true};
    bool scan{true};
    bool m_detector{true};
    bool dynamic_obstacles{true};
    bool occupancy{true};
    bool surface{true};
    bool esdf{true};
    bool global_route{true};
    bool local_trajectory{true};
    bool trail{true};
    bool robot_box{true};
    bool tf_frames{true};
    bool goal_marker{true};
    float point_size{3.0F};
  };

  /** @brief 交互工具模式。 */
  enum class ToolMode { kInteract, kGoal, kMeasure };

  /** @brief 本地 OpenGL 3D RViz 视口组件，支持真三维透视与地面射线选点。 */
  class GlViewport : public QOpenGLWidget {
    Q_OBJECT
  public:
    explicit GlViewport(QWidget* parent = nullptr);

    void setFrame(const ViewerFrame& frame);
    void setLayers(const ViewerLayers& layers);
    void setToolMode(ToolMode mode);
    void setTopDown(bool top_down);
    void setFollowRobot(bool follow);
    void resetCamera();
    void fitMap();
    void clearMeasure();

  signals:
    void goalPicked(double x, double y, double z, double yaw_rad);
    void hoverChanged(double x, double y, double z, bool valid);
    void measureUpdated(QString summary);

  protected:
    void initializeGL() override;
    void resizeGL(int w, int h) override;
    void paintGL() override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;

  private:
    bool unprojectToGround(const QPoint& pos, double ground_z,
                           core::Vec3d& out) const;
    void computeMatrices(Eigen::Matrix4d& proj, Eigen::Matrix4d& view) const;
    void drawGrid(double z) const;
    void drawMapPoints() const;
    void drawOccupancyVoxels() const;
    void drawSurfaceAndEsdf() const;
    void drawDynamicObstacles() const;
    void drawRobotBox() const;
    void drawPolyline(const std::vector<core::Vec3d>& pts, float r, float g,
                      float b, float width) const;
    void drawTfFrames() const;
    void drawGoalPreview() const;

    ViewerFrame frame_;
    ViewerLayers layers_;
    ToolMode tool_{ToolMode::kInteract};
    bool top_down_{false};
    bool follow_{false};
    bool has_fit_{false};
    core::Vec3d target_{0.0, 0.0, 0.0};
    double distance_{14.0};
    double azimuth_{-0.65};
    double elevation_{0.75};
    std::string last_identity_;
    std::string last_sequence_;
    std::vector<core::Vec3d> trail_;
    QPoint last_mouse_;
    bool dragging_orbit_{false};
    bool dragging_pan_{false};
    bool dragging_goal_{false};
    core::Vec3d goal_start_{core::Vec3d::Zero()};
    double goal_yaw_{0.0};
    std::vector<core::Vec3d> measure_pts_;
    std::vector<float> map_xyz_;
    std::vector<float> map_rgba_;
    std::vector<float> scan_xyz_;
    std::vector<float> mdetector_xyz_;
  };
}  // namespace pure::ui
