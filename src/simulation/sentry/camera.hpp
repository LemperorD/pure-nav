#pragma once

#include <QImage>
#include <memory>

#include "course.hpp"

namespace pure::simulation::sentry {
  /// @brief 独占同线程 EGL 上下文，复用相同 MuJoCo 数据绘制窗口和离屏帧。
  class Camera {
  public:
    /// @brief 绑定场景的模型资源，场景生命周期须长于本对象。
    explicit Camera(Course& scene);
    ~Camera();
    /// @brief 按仿真时间更新跟车方向，独立于图形帧率。
    void advance();
    /// @brief 返回当前跟车或俯视画面，不推进物理时间。
    QImage image();
    /// @brief 恢复沿行进方向跟车，角度单位为度。
    void follow();
    bool overhead{false}, automatic{true};
    double azimuth{}, elevation{-39}, distance{3.8};

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
  };
}  // namespace pure::simulation::sentry
