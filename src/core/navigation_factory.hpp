#pragma once

#include <memory>
#include <optional>

#include "pure_nav/point_cloud.hpp"
#include "pure_nav/types.hpp"

// 产品接口：算法实现通过这些接口接入，不暴露具体算法类型。
class ILocalizer {
 public:
  virtual ~ILocalizer() = default;
  // initial、pose 和 map 使用地图坐标系；measured 使用机体坐标系。
  virtual void reset(pure_nav::Pose initial) = 0;
  virtual void predict(pure_nav::Velocity measured, double dt) = 0;
  // scan 使用机体坐标系；失败返回 false，调用方应检查 healthy()。
  [[nodiscard]] virtual bool correct(const pure_nav::PointCloud& scan,
                                     const pure_nav::Grid& map) = 0;
  [[nodiscard]] virtual pure_nav::Pose pose() const = 0;
  [[nodiscard]] virtual bool healthy() const = 0;
};

class IPlanner {
 public:
  virtual ~IPlanner() = default;
  // 输入输出均使用地图坐标系。无可行路径返回 nullopt；成功路径非空。
  [[nodiscard]] virtual std::optional<pure_nav::Path> plan(
      const pure_nav::Grid& map, pure_nav::Pose start, pure_nav::Pose goal) = 0;
};

class IController {
 public:
  virtual ~IController() = default;
  // 清除积分、历史误差等状态；更换任务时由调用方执行。
  virtual void reset() = 0;
  // path、pose 使用地图坐标系，measured 和返回速度使用机体坐标系。
  // dt 为正秒数。失败返回 nullopt；到达终点返回零速度。
  [[nodiscard]] virtual std::optional<pure_nav::Velocity> control(
      const pure_nav::Path& path, pure_nav::Pose pose,
      pure_nav::Velocity measured, double dt) = 0;
};

// 保留模板的分类继承关系：各子工厂只负责自己的产品。
// 算法参数由具体工厂构造函数接收；create* 每次返回独立、非空的
// unique_ptr，转移唯一所有权；创建失败抛出异常。
// 引用参数仅同步借用，需要长期保存时实现必须自行复制。
// 默认不保证线程安全；时间为秒、长度为米、角度为弧度。
class INavigationFactory {
 public:
  virtual ~INavigationFactory() = 0;
};

inline INavigationFactory::~INavigationFactory() = default;

// 虚继承允许一个具体工厂同时实现多个子工厂，共享唯一分类基类。
class ILocalizeFactory : public virtual INavigationFactory {
 public:
  [[nodiscard]] virtual std::unique_ptr<ILocalizer> createLocalizer(
      pure_nav::Pose initial) const = 0;
};

class IPlanningFactory : public virtual INavigationFactory {
 public:
  [[nodiscard]] virtual std::unique_ptr<IPlanner> createPlanner() const = 0;
};

class IControlFactory : public virtual INavigationFactory {
 public:
  [[nodiscard]] virtual std::unique_ptr<IController> createController() const = 0;
};
