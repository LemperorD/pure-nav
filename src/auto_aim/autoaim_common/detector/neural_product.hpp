#pragma once

#include <memory>
#include <string>

#include "detector/armor_network.hpp"
#include "factory/autoaim_factory.hpp"

namespace pure::autoaim::detail {

  /** @brief 神经网络检测产品公共生命周期与 core 数据转换。
   * @note 实例由调度线程串行调用；init 失败抛异常，detect 失败返回 kInvalid。
   */
  class NeuralDetector : public core::IDetector {
  public:
    /** @brief 工厂持有的只读配置快照。 */
    struct Options {
      detector::NetworkOptions network;  ///< 模型、设备和后处理参数。
      double frequency_hz{60};           ///< 建议调度频率，Hz。
    };
    /** @brief SDK 工厂，调用时才初始化设备与模型。 */
    using EngineCreator = std::unique_ptr<detector::InferenceEngine> (*)(
        const detector::NetworkOptions&);

    /** @brief 加载或重新加载模型；失败清除旧会话并抛异常。 */
    void init() final;
    /** @brief 返回配置的建议频率，Hz。 */
    double getFreq() const noexcept final;
    /** @brief 同步检测当前帧，保留图像头；未初始化或失败返回 kInvalid。 */
    core::DetectionFrame detect(const core::Image& image) final;
    /** @brief 最近一次初始化/检测失败原因；成功检测后清空。 */
    const std::string& lastError() const noexcept;

  protected:
    /** @brief 保存参数及引擎工厂，不加载模型；非法参数抛 invalid_argument。 */
    NeuralDetector(Options options, EngineCreator creator);

  private:
    Options options_;
    EngineCreator creator_;
    std::unique_ptr<detector::InferenceEngine> engine_;
    std::string last_error_;
  };

  /** @brief NVIDIA 机载设备的 TensorRT/CUDA IDetector 实例。 */
  class CudaDetector final : public NeuralDetector {
  public:
    /** @brief 保存 TensorRT engine 配置；调用 init 时分配 CUDA 资源。 */
    explicit CudaDetector(Options options);
  };

  /** @brief 通用 CPU 机载设备的 ONNX Runtime IDetector 实例。 */
  class OnnxRuntimeDetector final : public NeuralDetector {
  public:
    /** @brief 保存 ONNX 配置；调用 init 时建立优化推理会话。 */
    explicit OnnxRuntimeDetector(Options options);
  };

  /** @brief Intel CPU/GPU 等 OpenVINO 支持设备的 IDetector 实例。 */
  class OpenVinoDetector final : public NeuralDetector {
  public:
    /** @brief 保存 ONNX/IR 配置；调用 init 时在指定设备编译模型。 */
    explicit OpenVinoDetector(Options options);
  };

}  // namespace pure::autoaim::detail
