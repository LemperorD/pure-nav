#pragma once

#include "data/autoaim_ds.hpp"
#include "factory/abstract.hpp"

namespace pure::core {
  /// @brief 自瞄算法模块类别。
  enum class AutoAimModule : std::uint8_t { kDetector, kTracker, kSolver };
  /// @brief 自瞄产品公共接口，不负责相机采集或串口收发。
  class IAutoAimProduct : public IProduct {
  public:
    /// @brief 返回模块类别。
    virtual AutoAimModule module() const noexcept = 0;
  };
  /// @brief 自瞄工厂接口，只接受自瞄产品。
  class IAutoAimFactory : public ITypedFactory<IAutoAimProduct> {};
  /// @brief 使用具体算法或构造回调创建自瞄产品。
  /// @tparam Product 具体自瞄产品类。
  template <typename Product>
  using AutoAimFactory = ConcreteFactory<Product, IAutoAimFactory>;
  /// @brief 从图像中检测比赛目标，推理结果保留原图身份。
  class IDetector : public IAutoAimProduct {
  public:
    /// @brief 返回检测模块类别。
    AutoAimModule module() const noexcept final {
      return AutoAimModule::kDetector;
    }
    /// @brief 处理单帧图像；有效的空检测与推理失败必须区分。
    /// @param image 拥有数据且像素布局明确的输入。
    virtual DetectionFrame detect(const Image& image) = 0;
  };
  /// @brief 结合标定和同步姿态估计三维目标并保持跟踪身份。
  class ITracker : public IAutoAimProduct {
  public:
    /// @brief 返回跟踪模块类别。
    AutoAimModule module() const noexcept final {
      return AutoAimModule::kTracker;
    }
    /// @brief 更新三维估计；无观测时只能在有效期限内预测。
    /// @param input 原图、标定及曝光时刻的观察者状态。
    /// @param detections 与原图时间、会话、序号一致的检测。
    virtual TargetState track(const AutoAimInput& input,
                              const DetectionFrame& detections) = 0;
    /**
     * @brief 从最近 track 快照生成控制预测序列，不改变滤波/关联历史。
     * @param request 含控制时刻和后续采样网格的请求。
     * @return 依据该算法运动模型产生的序列；失效或过期时为空。
     * @note 与 track 不可并发；非法网格抛 invalid_argument。
     */
    virtual TargetPrediction predict(
        const TargetPredictionRequest& request) const = 0;
  };
  /// @brief 使用三维目标和观察者反馈解算云台角度或闭环角速度。
  class IAimSolver : public IAutoAimProduct {
  public:
    /// @brief 返回解算模块类别。
    AutoAimModule module() const noexcept final {
      return AutoAimModule::kSolver;
    }
    /// @brief 解算云台输出，过期目标或无效姿态返回无效结果。
    /// @param target 预测器提供的序列，首点必须为 now_ns；PID 读取首点。
    /// @param observer 当前观察者状态，包含坡面姿态。
    /// @param now_ns 当前单调时钟时间。
    /// @return 由 control_mode 指明执行语义的角度或角速度指令。
    virtual AimSolution solve(const TargetPrediction& target,
                              const ObserverState& observer,
                              Timestamp now_ns) = 0;
    /** @brief 返回本控制器需要的预测网格；默认只请求当前时刻。 */
    virtual TargetPredictionRequest predictionRequest(Timestamp now_ns) const {
      return {now_ns, 10000000, 1};
    }
  };
}  // namespace pure::core
