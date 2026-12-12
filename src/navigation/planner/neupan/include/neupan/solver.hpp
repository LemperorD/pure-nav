#pragma once

#include <string>
#include <vector>

#include "data/nav_ds.hpp"

namespace pure::planner::detail {
  /**
   * @brief 独占一个常驻 CPU 推理进程，按帧同步求解，不可并发调用。
   * @note 初始化失败抛异常，通信超时后停止使用该进程。
   */
  class NeuPanSolver {
  public:
    NeuPanSolver();
    ~NeuPanSolver();
    NeuPanSolver(const NeuPanSolver&) = delete;
    NeuPanSolver& operator=(const NeuPanSolver&) = delete;

    /**
     * @brief 根据已检查的引导线及占据体素生成地图系平面轨迹。
     * @param[in] input 已通过快照和占据体检查的规划输入。
     * @param[in] guide 从当前位置起的引导点（m）。
     * @param[in] speed 平移限速（m/s）。
     * @return 预测位置和区间速度，失败返回空，调用者仍需复核扫掠区域。
     */
    std::vector<core::TrajectoryPoint> solve(
        const core::PlanningInput& input, const std::vector<core::Vec3d>& guide,
        double speed);

  private:
    void stop();
    std::string receive(int timeout_ms);
    int socket_{-1};
    int pid_{-1};
  };
}  // namespace pure::planner::detail
