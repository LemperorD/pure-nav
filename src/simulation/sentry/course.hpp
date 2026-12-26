#pragma once

#include <mujoco/mujoco.h>

#include <Eigen/Core>
#include <array>
#include <memory>
#include <vector>

#include "odometry.hpp"
namespace pure::simulation::sentry {
  using Point = Eigen::Vector2d;
  /// @brief 由场地射线生成的栅格，坐标原点在场地中心，单位 m。
  struct Field {
    static constexpr int width = 350, height = 188;
    static constexpr double cell = .08;
    enum Surface { kFloor, kDeck, kWall, kBeam };
    std::vector<unsigned char> surface, costs;
    std::vector<int> beams;  ///< 横梁的 MuJoCo geom 索引。
    /// @brief 由静态几何分组测量支撑面和横梁净空，并对障碍做车身膨胀。
    Field(const mjModel* model, const mjData* data);
    /// @brief 检查车中心所在栅格是否在场地内且足迹可通行。
    bool free(Point p) const;
    /// @brief 检查整条线段的连续足迹，越界或遇阻返回 false。
    bool clear(Point from, Point to) const;
    /// @brief 返回含精确终点的 A* 折线，不可达时返回空路径。
    std::vector<Point> plan(Point from, Point to) const;
  };

  /// @brief 限高通行状态，折叠和复位完成均由物理关节反馈确认。
  enum class Phase { kSpin, kBraking, kFolding, kPassage, kUnfolding };

  /// @brief 单线程哨兵动力学仿真，所有位置均在场地世界系，单位 m。
  class Course {
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_;
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data_;

  public:
    /// @brief 加载构建生成的 MJCF，模型不完整或分配失败时抛异常。
    /// @param[in] use_lio 使用 Point-LIO 反馈。关闭时用真值作为对照。
    explicit Course(bool use_lio = true);
    /// @brief 在巡航首次推进前开启 Point-LIO 调试录包。
    void record(const std::filesystem::path& directory);
    /// @brief 完成 MCAP 文件并校验录包状态。
    void finishRecording();
    /// @brief 重置仿真，默认开始两条限高通道的巡航。
    void reset(bool demo = true);
    /// @brief 用地图目标代替当前任务，拒绝非法目标并停车。
    bool navigate(Point target);
    /// @brief 撤销任务并刹停，横梁附近仍保持收拢。
    void cancel();
    /// @brief 推进 20 ms，非零手动输入覆盖导航，速度为地图系 m/s。
    void advance(Point manual = Point::Zero(), double turn = 0);
    /// @brief 当前底盘世界系位置。
    Point position() const;
    /// @brief 当前底盘世界系平移速度，m/s。
    Point velocity() const;
    /// @brief 当前底盘航向，rad。
    double yaw() const;
    /// @brief 当前折叠进度，1 为收拢。
    double fold() const;
    /// @brief 只读借用模型，随 Course 销毁。
    const mjModel* model() const {
      return model_.get();
    }
    /// @brief 借用仿真数据供同线程渲染使用，禁止覆盖物理状态。
    mjData* data() const {
      return data_.get();
    }

    const Field field;
    const bool estimating;  ///< 是否采用 Point-LIO。
    bool tracking{};        ///< 最近一次定位是否处于跟踪状态。
    Point estimate{Point::Zero()};
    double residual{}, worst{};  ///< 估计位置与真值的当前及最大平面误差，m。
    int estimates{};
    const std::array<Point, 5> stops{
        {{-7.25, 6.4},
         {7.35, 6.4},
         {9.45, -6.35},
         {-7.35, -6.4},
         {-9.6, 2.45}}
    };
    std::vector<Point> route, trail;
    std::vector<Eigen::Vector3d> points;
    Phase phase{};
    int reached{}, contacts{}, crossings{};
    bool touring{}, rejected{}, arrived{}, manual_active{}, spin{true};
    double sensor_heading{}, travelled{}, min_gap{}, max_rate{};

  private:
    Odometry lio_;
    int ticks_{};
    core::Vec3d mount_{};
    void drive(Point velocity, double spin_rate);
    void measureClearance();
    void scan();
    Point track();
    bool setRoute(Point target);
    void posture(Point& velocity, double& spin_rate);
    double lift_{}, heading_{};
    int entry_side_{};
    bool under_{};
    int lidar_{}, fold_{}, pitch_{}, yaw_{};
  };
}  // namespace pure::simulation::sentry
