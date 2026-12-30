#pragma once

#include <QMainWindow>
#include <filesystem>
#include <functional>

class QLabel;
class QDoubleSpinBox;
class QPlainTextEdit;
class QSlider;
class QTreeWidget;
class QTreeWidgetItem;
class QAction;

namespace pure::ui {
  class GlViewport;
  struct ViewerFrame;
  struct ViewerLayers;

  /** @brief Qt5 + OpenGL 本地 RViz 风格导航调试窗口。 */
  class RvizWindow : public QMainWindow {
    Q_OBJECT
  public:
    explicit RvizWindow(std::filesystem::path snapshot,
                        std::function<bool()> stop_requested = {},
                        QWidget* parent = nullptr);

  private slots:
    void pollSnapshot();
    void syncLayersFromTree();
    void sendGoal(double x, double y, double z, double yaw_rad,
                  const char* action);
    void sendMotion(const char* mode);

  private:
    void buildMenusAndToolbars();
    void buildDocks();
    void applyDarkTheme();
    void updateTelemetry(const ViewerFrame& frame);
    void updateConsole(const ViewerFrame& frame);

    std::filesystem::path snapshot_;
    std::function<bool()> stop_requested_;
    GlViewport* viewport_{nullptr};
    QTreeWidget* display_tree_{nullptr};
    QPlainTextEdit* console_{nullptr};
    QLabel* status_badge_{nullptr};
    QLabel* pose_label_{nullptr};
    QLabel* planning_label_{nullptr};
    QLabel* obstacle_label_{nullptr};
    QLabel* coord_label_{nullptr};
    QDoubleSpinBox* spin_rate_{nullptr};
    QSlider* point_size_{nullptr};
    QAction* act_interact_{nullptr};
    QAction* act_goal_{nullptr};
    QAction* act_measure_{nullptr};
    QAction* act_follow_{nullptr};
    QAction* act_pause_{nullptr};
    bool paused_{false};
    std::filesystem::file_time_type last_mtime_{};
    bool has_mtime_{false};
    std::int64_t last_published_ms_{0};
    std::int64_t last_goal_id_{0};
    std::string last_session_;
    int last_frame_id_{1};
    bool last_accepts_goals_{false};
    int last_state_status_{0};
  };
}  // namespace pure::ui
