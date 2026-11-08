#pragma once

#include <array>
#include <memory>
#include <optional>
#include <vector>

// 抽象层只借用图像；具体检测器自行包含 OpenCV 定义。
namespace cv {
class Mat;
}

namespace auto_aim {
struct ImagePoint {
  double x{};
  double y{};
};

struct Detection {
  int class_id{-1};
  double confidence{};  // [0, 1]
  // 像素坐标，顺序：左上、右上、右下、左下。
  std::array<ImagePoint, 4> corners{};
};

struct GimbalState {
  double yaw{};
  double pitch{};
  double yaw_rate{};
  double pitch_rate{};
};

struct AimTarget {
  int target_id{-1};
  double yaw{};
  double pitch{};
  double distance{};  // 米
};

struct GimbalCommand {
  double yaw{};
  double pitch{};
  bool fire{false};  // 具体控制器通过自己的判据显式允许射击。
};
}  // namespace auto_aim

class IDetector {
 public:
  virtual ~IDetector() = default;
  // 同步借用图像，不保存数据指针；未检测到目标返回空集合。
  [[nodiscard]] virtual std::vector<auto_aim::Detection> detect(
      const cv::Mat& image) = 0;
};

class IPredictor {
 public:
  virtual ~IPredictor() = default;
  virtual void reset() = 0;
  // stamp 为图像采样时刻（单调时钟秒），gimbal 为该时刻云台状态。
  // horizon 为非负预测时长（秒）；无有效目标返回 nullopt。
  // 空 detections 表示本帧未检出，由实现选择短时外推或返回 nullopt。
  // 相机标定、坐标变换和弹道参数由具体工厂提供。
  [[nodiscard]] virtual std::optional<auto_aim::AimTarget> predict(
      const std::vector<auto_aim::Detection>& detections,
      const auto_aim::GimbalState& gimbal, double stamp, double horizon) = 0;
};

class IGimbalController {
 public:
  virtual ~IGimbalController() = default;
  virtual void reset() = 0;
  // dt 为正秒数。target 为空时必须保持当前角度且 fire=false。
  [[nodiscard]] virtual auto_aim::GimbalCommand control(
      const std::optional<auto_aim::AimTarget>& target,
      const auto_aim::GimbalState& current, double dt) = 0;
};

// yaw/pitch 均为同一云台基座坐标系中的绝对角度（弧度），
// yaw 绕 +Z，pitch 抬头为正；角速度为 rad/s。
// 各子工厂只创建自己的产品；配置由具体工厂构造函数接收。
// create* 每次返回独立、非空的 unique_ptr，失败抛出异常。
// 引用参数仅同步借用，默认不保证线程安全。
class IAutoAimFactory {
 public:
  virtual ~IAutoAimFactory() = 0;
};

inline IAutoAimFactory::~IAutoAimFactory() = default;

// 虚继承允许一个具体工厂同时实现多个子工厂，共享唯一分类基类。
class IDetectionFactory : public virtual IAutoAimFactory {
 public:
  [[nodiscard]] virtual std::unique_ptr<IDetector> createDetector() const = 0;
};

class IPredictionFactory : public virtual IAutoAimFactory {
 public:
  [[nodiscard]] virtual std::unique_ptr<IPredictor> createPredictor() const = 0;
};

class IGimbalCtrlFactory : public virtual IAutoAimFactory {
 public:
  [[nodiscard]] virtual std::unique_ptr<IGimbalController>
  createGimbalController() const = 0;
};
