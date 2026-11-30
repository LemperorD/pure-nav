#include <stdexcept>

#include "detector/armor_network.hpp"

#ifdef PURE_NAV_HAS_TENSORRT
#include <NvInfer.h>
#include <cuda_runtime_api.h>

#include <algorithm>
#include <fstream>
#include <iterator>
#include <mutex>
#include <utility>

#if NV_TENSORRT_MAJOR < 10
#error "pure-nav TensorRT detector requires TensorRT 10 or newer"
#endif

namespace pure::autoaim::detector {
  namespace {
    void checkCuda(cudaError_t status) {
      if (status != cudaSuccess) {
        throw std::runtime_error(std::string("CUDA: ")
                                 + cudaGetErrorString(status));
      }
    }

    // TensorRT 可能从内部工作线程记录错误，日志状态必须独立同步。
    class Logger final : public nvinfer1::ILogger {
    public:
      void log(Severity severity, const char* message) noexcept override {
        if (severity <= Severity::kERROR) {
          try {
            std::lock_guard<std::mutex> lock(mutex_);
            error_ = message;
          } catch (...) {
            // ILogger 的 noexcept 契约不允许分配失败向 SDK 传播。
          }
        }
      }
      std::string error() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return error_;
      }

    private:
      mutable std::mutex mutex_;
      std::string error_{"TensorRT initialization or inference failed"};
    };

    // CUDA 当前设备属于调用线程；切换设备后恢复，避免影响其他模块。
    class DeviceScope {
    public:
      explicit DeviceScope(int device) {
        checkCuda(cudaGetDevice(&previous_));
        checkCuda(cudaSetDevice(device));
      }
      ~DeviceScope() {
        (void)cudaSetDevice(previous_);
      }
      DeviceScope(const DeviceScope&) = delete;
      DeviceScope& operator=(const DeviceScope&) = delete;

    private:
      int previous_{0};
    };

    class TensorRtEngine final : public InferenceEngine {
    public:
      explicit TensorRtEngine(NetworkOptions options)
          : options_(std::move(options)) {
      }

      ~TensorRtEngine() override {
        // 初始化失败也走同一清理路径；先等 GPU 停止引用缓冲再释放会话。
        if (stream_ || input_ || output_ || runtime_) {
          int previous = -1;
          (void)cudaGetDevice(&previous);
          (void)cudaSetDevice(options_.device_id);
          if (stream_) {
            (void)cudaStreamSynchronize(stream_);
          }
          context_.reset();
          if (input_) {
            (void)cudaFree(input_);
          }
          if (output_) {
            (void)cudaFree(output_);
          }
          if (stream_) {
            (void)cudaStreamDestroy(stream_);
          }
          engine_.reset();
          runtime_.reset();
          if (previous >= 0) {
            (void)cudaSetDevice(previous);
          }
        }
      }

      void load() {
        const DeviceScope device(options_.device_id);
        std::ifstream file(options_.model_path, std::ios::binary);
        if (!file) {
          throw std::runtime_error("cannot open TensorRT engine: "
                                   + options_.model_path.string());
        }
        const std::vector<char> bytes{std::istreambuf_iterator<char>(file), {}};
        if (bytes.empty()) {
          throw std::runtime_error("empty TensorRT engine");
        }
        runtime_.reset(nvinfer1::createInferRuntime(logger_));
        if (!runtime_) {
          throw std::runtime_error(logger_.error());
        }
        engine_.reset(
            runtime_->deserializeCudaEngine(bytes.data(), bytes.size()));
        if (!engine_ || engine_->getNbIOTensors() != 2) {
          throw std::runtime_error(
              std::string("expected one TensorRT input and output: ")
              + logger_.error());
        }
        for (int i = 0; i < engine_->getNbIOTensors(); ++i) {
          const char* name = engine_->getIOTensorName(i);
          if (engine_->getTensorIOMode(name)
              == nvinfer1::TensorIOMode::kINPUT) {
            input_name_ = name;
          } else {
            output_name_ = name;
          }
          if (engine_->getTensorLocation(name)
                  != nvinfer1::TensorLocation::kDEVICE
              || engine_->getTensorFormat(name)
                     != nvinfer1::TensorFormat::kLINEAR
              || (engine_->getTensorDataType(name) != nvinfer1::DataType::kFLOAT
                  && engine_->getTensorDataType(name)
                         != nvinfer1::DataType::kHALF)) {
            throw std::runtime_error(
                "TensorRT requires linear device FP32/FP16 I/O");
          }
        }
        if (input_name_.empty() || output_name_.empty()) {
          throw std::runtime_error(
              "TensorRT requires one input and one output");
        }
        context_.reset(engine_->createExecutionContext());
        if (!context_) {
          throw std::runtime_error(logger_.error());
        }
        const nvinfer1::Dims4 dims{1, 3, options_.input_height,
                                   options_.input_width};
        const auto declared = engine_->getTensorShape(input_name_.c_str());
        validateInputShape(shapeOf(declared), options_);
        if (!context_->setInputShape(input_name_.c_str(), dims)) {
          throw std::runtime_error("TensorRT input shape is outside profile 0");
        }
        output_shape_ = shapeOf(context_->getTensorShape(output_name_.c_str()));
        validateOutputShape(output_shape_, options_.model);
        input_half_ = engine_->getTensorDataType(input_name_.c_str())
                   == nvinfer1::DataType::kHALF;
        output_half_ = engine_->getTensorDataType(output_name_.c_str())
                    == nvinfer1::DataType::kHALF;
        input_count_ = elementCount(
            {1, 3, options_.input_height, options_.input_width});
        output_count_ = elementCount(output_shape_);
        checkCuda(cudaStreamCreate(&stream_));
        checkCuda(cudaMalloc(&input_, input_count_ * (input_half_ ? 2 : 4)));
        checkCuda(cudaMalloc(&output_, output_count_ * (output_half_ ? 2 : 4)));
        if (!context_->setTensorAddress(input_name_.c_str(), input_)
            || !context_->setTensorAddress(output_name_.c_str(), output_)) {
          throw std::runtime_error("TensorRT failed to bind I/O buffers");
        }
        half_input_.resize(input_half_ ? input_count_ : 0);
        half_output_.resize(output_half_ ? output_count_ : 0);
      }

      Tensor infer(const Tensor& input) override {
        validateInputShape(input.shape, options_);
        if (input.values.size() != input_count_) {
          throw std::invalid_argument("TensorRT input size mismatch");
        }
        const DeviceScope device(options_.device_id);
        Tensor result;
        result.shape = output_shape_;
        result.values.resize(output_count_);
        if (input_half_) {
          std::transform(input.values.begin(), input.values.end(),
                         half_input_.begin(), floatToHalf);
        }
        // 同步完成后才交还当前帧；任何 CUDA
        // 失败也需等待在途拷贝结束，避免悬空指针。
        try {
          checkCuda(cudaMemcpyAsync(
              input_,
              input_half_ ? static_cast<const void*>(half_input_.data())
                          : input.values.data(),
              input_count_ * (input_half_ ? 2 : 4), cudaMemcpyHostToDevice,
              stream_));
          if (!context_->enqueueV3(stream_)) {
            throw std::runtime_error(logger_.error());
          }
          checkCuda(cudaMemcpyAsync(
              output_half_ ? static_cast<void*>(half_output_.data())
                           : result.values.data(),
              output_, output_count_ * (output_half_ ? 2 : 4),
              cudaMemcpyDeviceToHost, stream_));
          checkCuda(cudaStreamSynchronize(stream_));
        } catch (...) {
          (void)cudaStreamSynchronize(stream_);
          throw;
        }
        if (output_half_) {
          std::transform(half_output_.begin(), half_output_.end(),
                         result.values.begin(), halfToFloat);
        }
        return result;
      }

    private:
      static std::vector<std::int64_t> shapeOf(const nvinfer1::Dims& dims) {
        if (dims.nbDims < 1) {
          throw std::invalid_argument("unresolved TensorRT tensor shape");
        }
        return {dims.d, dims.d + dims.nbDims};
      }

      NetworkOptions options_;
      Logger logger_;
      std::unique_ptr<nvinfer1::IRuntime> runtime_;
      std::unique_ptr<nvinfer1::ICudaEngine> engine_;
      std::unique_ptr<nvinfer1::IExecutionContext> context_;
      cudaStream_t stream_{nullptr};
      void* input_{nullptr};
      void* output_{nullptr};
      std::string input_name_, output_name_;
      std::vector<std::int64_t> output_shape_;
      std::size_t input_count_{0}, output_count_{0};
      bool input_half_{false}, output_half_{false};
      std::vector<std::uint16_t> half_input_, half_output_;
    };
  }  // namespace

  std::unique_ptr<InferenceEngine> makeTensorRtEngine(
      const NetworkOptions& options) {
    auto engine = std::make_unique<TensorRtEngine>(options);
    engine->load();
    return engine;
  }
}  // namespace pure::autoaim::detector
#else
namespace pure::autoaim::detector {
  std::unique_ptr<InferenceEngine> makeTensorRtEngine(const NetworkOptions&) {
    throw std::runtime_error(
        "TensorRT detector unavailable: build with "
        "PURE_NAV_DETECTOR_TENSORRT=ON and TensorRT 10+ / CUDA SDKs");
  }
}  // namespace pure::autoaim::detector
#endif
