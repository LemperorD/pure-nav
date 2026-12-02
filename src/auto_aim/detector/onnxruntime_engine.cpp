#include <stdexcept>

#include "detector/armor_network.hpp"

#ifdef PURE_NAV_HAS_ONNXRUNTIME
#include <onnxruntime_cxx_api.h>

#include <algorithm>
#include <utility>

namespace pure::autoaim::detector {
  namespace {
    class OnnxRuntimeEngine final : public InferenceEngine {
    public:
      explicit OnnxRuntimeEngine(const NetworkOptions& options)
          : options_(options),
            env_(ORT_LOGGING_LEVEL_WARNING, "pure_nav_detector") {
        Ort::SessionOptions settings;
        settings.SetIntraOpNumThreads(options.num_threads);
        settings.SetGraphOptimizationLevel(
            GraphOptimizationLevel::ORT_ENABLE_ALL);
        session_ = std::make_unique<Ort::Session>(
            env_, options.model_path.c_str(), settings);
        if (session_->GetInputCount() != 1 || session_->GetOutputCount() != 1) {
          throw std::invalid_argument(
              "ONNX model must have one input and one output");
        }
        Ort::AllocatorWithDefaultOptions allocator;
        input_name_ = session_->GetInputNameAllocated(0, allocator).get();
        output_name_ = session_->GetOutputNameAllocated(0, allocator).get();
        // TypeInfo 必须活到 TensorInfo 使用结束，后者借用前者管理的元数据。
        const auto input_type = session_->GetInputTypeInfo(0);
        const auto input_info = input_type.GetTensorTypeAndShapeInfo();
        validateInputShape(input_info.GetShape(), options);
        input_half_ = input_info.GetElementType()
                   == ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT16;
        if (!input_half_
            && input_info.GetElementType()
                   != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT) {
          throw std::invalid_argument("ONNX model input must be FP32 or FP16");
        }
        const auto output_type = session_->GetOutputTypeInfo(0);
        const auto output_info = output_type.GetTensorTypeAndShapeInfo();
        if (output_info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT
            && output_info.GetElementType()
                   != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT16) {
          throw std::invalid_argument("ONNX model output must be FP32 or FP16");
        }
        // 动态候选维度在首次 Run 后检查，输入维度已由配置固定。
        auto shape = output_info.GetShape();
        for (auto& dim : shape) {
          if (dim < 0) {
            dim = 1;
          }
        }
        validateOutputShape(shape, options.model);
      }

      Tensor infer(const Tensor& input) override {
        validateInputShape(input.shape, options_);
        if (input.values.size() != elementCount(input.shape)) {
          throw std::invalid_argument("ONNX input size mismatch");
        }
        auto memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator,
                                                 OrtMemTypeDefault);
        std::vector<std::uint16_t> half;
        Ort::Value tensor{nullptr};
        if (input_half_) {
          half.resize(input.values.size());
          std::transform(input.values.begin(), input.values.end(), half.begin(),
                         floatToHalf);
          tensor = Ort::Value::CreateTensor(
              memory, half.data(), half.size() * sizeof(std::uint16_t),
              input.shape.data(), input.shape.size(),
              ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT16);
        } else {
          tensor = Ort::Value::CreateTensor<float>(
              memory, const_cast<float*>(input.values.data()),
              input.values.size(), input.shape.data(), input.shape.size());
        }
        const char* inputs[]{input_name_.c_str()};
        const char* outputs[]{output_name_.c_str()};
        auto values = session_->Run(Ort::RunOptions{nullptr}, inputs, &tensor,
                                    1, outputs, 1);
        const auto info = values[0].GetTensorTypeAndShapeInfo();
        Tensor result;
        result.shape = info.GetShape();
        validateOutputShape(result.shape, options_.model);
        const auto count = elementCount(result.shape);
        result.values.resize(count);
        if (info.GetElementType() == ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT16) {
          const auto* data = static_cast<const std::uint16_t*>(
              values[0].GetTensorRawData());
          std::transform(data, data + count, result.values.begin(),
                         halfToFloat);
        } else {
          const auto* data = values[0].GetTensorData<float>();
          std::copy(data, data + count, result.values.begin());
        }
        return result;
      }

    private:
      NetworkOptions options_;
      Ort::Env env_;
      std::unique_ptr<Ort::Session> session_;
      std::string input_name_, output_name_;
      bool input_half_{false};
    };
  }  // namespace

  std::unique_ptr<InferenceEngine> makeOnnxRuntimeEngine(
      const NetworkOptions& options) {
    return std::make_unique<OnnxRuntimeEngine>(options);
  }
}  // namespace pure::autoaim::detector
#else
namespace pure::autoaim::detector {
  std::unique_ptr<InferenceEngine> makeOnnxRuntimeEngine(
      const NetworkOptions&) {
    throw std::runtime_error(
        "ONNX Runtime detector unavailable: build with "
        "PURE_NAV_DETECTOR_ONNXRUNTIME=ON and ONNXRUNTIME_ROOT");
  }
}  // namespace pure::autoaim::detector
#endif
