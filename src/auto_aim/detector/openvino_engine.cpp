#include <stdexcept>

#include "detector/armor_network.hpp"

#ifdef PURE_NAV_HAS_OPENVINO
#include <algorithm>
#include <openvino/core/preprocess/pre_post_process.hpp>
#include <openvino/openvino.hpp>

namespace pure::autoaim::detector {
  namespace {
    class OpenVinoEngine final : public InferenceEngine {
    public:
      explicit OpenVinoEngine(const NetworkOptions& options)
          : options_(options) {
        auto model = core_.read_model(options.model_path.string());
        if (model->inputs().size() != 1 || model->outputs().size() != 1) {
          throw std::invalid_argument(
              "OpenVINO model must have one input and one output");
        }
        const auto shape = model->input().get_partial_shape();
        if (shape.rank().is_dynamic() || shape.rank().get_length() != 4) {
          throw std::invalid_argument("OpenVINO input rank must be 4");
        }
        std::vector<std::int64_t> dims;
        for (const auto& dim : shape) {
          dims.push_back(dim.is_dynamic() ? -1 : dim.get_length());
        }
        validateInputShape(dims, options);
        model->reshape(
            ov::Shape{1, 3, static_cast<std::size_t>(options.input_height),
                      static_cast<std::size_t>(options.input_width)});
        // 图像已统一完成 RGB/NCHW/像素缩放，此处仅桥接模型端口类型。
        ov::preprocess::PrePostProcessor pipeline(model);
        pipeline.input().tensor().set_element_type(ov::element::f32);
        pipeline.output().tensor().set_element_type(ov::element::f32);
        compiled_ = core_.compile_model(
            pipeline.build(), options.device,
            ov::hint::performance_mode(ov::hint::PerformanceMode::LATENCY));
        request_ = compiled_.create_infer_request();
        const auto output_shape = compiled_.output().get_partial_shape();
        if (output_shape.is_static()) {
          const auto fixed = output_shape.to_shape();
          validateOutputShape({fixed.begin(), fixed.end()}, options.model);
        }
      }

      Tensor infer(const Tensor& input) override {
        validateInputShape(input.shape, options_);
        if (input.values.size() != elementCount(input.shape)) {
          throw std::invalid_argument("OpenVINO input size mismatch");
        }
        // 使用请求拥有的输入缓冲，infer 返回后也不会留下借用局部数据的张量。
        auto tensor = request_.get_input_tensor();
        std::copy(input.values.begin(), input.values.end(),
                  tensor.data<float>());
        request_.infer();
        const auto output = request_.get_output_tensor();
        const auto shape = output.get_shape();
        Tensor result;
        result.shape.assign(shape.begin(), shape.end());
        validateOutputShape(result.shape, options_.model);
        const auto* data = output.data<const float>();
        result.values.assign(data, data + elementCount(result.shape));
        return result;
      }

    private:
      NetworkOptions options_;
      ov::Core core_;
      ov::CompiledModel compiled_;
      ov::InferRequest request_;
    };
  }  // namespace

  std::unique_ptr<InferenceEngine> makeOpenVinoEngine(
      const NetworkOptions& options) {
    return std::make_unique<OpenVinoEngine>(options);
  }
}  // namespace pure::autoaim::detector
#else
namespace pure::autoaim::detector {
  std::unique_ptr<InferenceEngine> makeOpenVinoEngine(const NetworkOptions&) {
    throw std::runtime_error(
        "OpenVINO detector unavailable: build with "
        "PURE_NAV_DETECTOR_OPENVINO=ON and OpenVINO_DIR");
  }
}  // namespace pure::autoaim::detector
#endif
