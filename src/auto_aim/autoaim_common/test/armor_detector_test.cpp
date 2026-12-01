#include <yaml-cpp/yaml.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <stdexcept>

#include "autoaim_common/detector.hpp"
#include "autoaim_common/detector/neural_product.hpp"
#include "detector/armor_network.hpp"
#include "test_check.hpp"

namespace {
  namespace net = pure::autoaim::detector;
  using namespace pure::core;
  using namespace pure::autoaim;

  class TemporaryDirectory {
  public:
    TemporaryDirectory() {
      path = std::filesystem::temp_directory_path()
           / ("pure-nav-armor-"
              + std::to_string(
                  std::chrono::steady_clock::now().time_since_epoch().count()));
      if (!std::filesystem::create_directory(path)) {
        throw std::runtime_error("cannot create detector test directory");
      }
    }
    ~TemporaryDirectory() {
      std::error_code error;
      std::filesystem::remove_all(path, error);
    }
    std::filesystem::path path;
  };

  template <typename Function>
  bool rejects(Function function) {
    try {
      function();
    } catch (const std::exception&) {
      return true;
    }
    return false;
  }

  net::NetworkOptions options() {
    net::NetworkOptions result;
    result.model_path = "test.onnx";
    result.input_scale = 1.0 / 255.0;
    result.input_width = 8;
    result.input_height = 8;
    return result;
  }

  net::Tensor armorOutput(bool v5, std::size_t candidates = 1) {
    net::Tensor result;
    result.shape =
        v5 ? std::vector<std::int64_t>{1, static_cast<std::int64_t>(candidates),
                                       22}
           : std::vector<std::int64_t>{1, 21,
                                       static_cast<std::int64_t>(candidates)};
    result.values.assign(net::elementCount(result.shape), 0);
    for (std::size_t n = 0; n < candidates; ++n) {
      const auto set = [&](int f, float value) {
        result.values[v5 ? n * 22 + f : f * candidates + n] = value;
      };
      set(v5 ? 10 : 1, 0.9f);  // 红色。
      set(v5 ? 16 : 7, 0.8f);  // 3 号步兵。
      if (v5) {
        set(8, 2.0f);
      }
      const int p = v5 ? 0 : 13;
      const float coordinates[]{2, 3, 2, 5, 6, 5, 6, 3};
      for (int i = 0; i < 8; ++i) {
        set(p + i, coordinates[i]);
      }
    }
    return result;
  }

  void testPreprocess() {
    const auto opts = options();
    // 带行 padding 的 4x2 BGR 图，缩放至 8x4，再上下各填充 2 行。
    std::vector<std::uint8_t> pixels(32, 0);
    for (int y = 0; y < 2; ++y) {
      for (int x = 0; x < 4; ++x) {
        pixels[y * 16 + x * 3] = 255;
        pixels[y * 16 + x * 3 + 2] = 64;
      }
    }
    const auto input = net::preprocess({pixels.data(), 4, 2, 16, 3, true},
                                       opts);
    CHECK(input.tensor.shape == std::vector<std::int64_t>({1, 3, 8, 8}));
    CHECK_NEAR(input.scale, 2.0, 1e-9);
    CHECK(input.pad_x == 0 && input.pad_y == 2);
    CHECK_NEAR(input.tensor.values[0], 124.0f / 255, 1e-6);
    CHECK_NEAR(input.tensor.values[16], 64.0f / 255, 1e-6);
    CHECK_NEAR(input.tensor.values[64 + 16], 0.0f, 1e-9);
    CHECK_NEAR(input.tensor.values[128 + 16], 1.0f, 1e-9);
    std::vector<std::uint8_t> mono(8, 127);
    const auto gray = net::preprocess({mono.data(), 4, 2, 4, 1, false}, opts);
    CHECK_NEAR(gray.tensor.values[16], gray.tensor.values[128 + 16], 1e-9);
    CHECK(rejects(
        [&] { net::preprocess({pixels.data(), 4, 2, 1, 3, false}, opts); }));
  }

  void testDecode() {
    auto opts = options();
    net::NetworkInput input;
    input.scale = 2;
    input.pad_y = 2;
    input.origin_width = 4;
    input.origin_height = 2;
    // V8 跨类别 NMS：两个位置重叠但分类不同的候选只输出一个。
    auto tensor = armorOutput(false, 2);
    tensor.values[7 * 2 + 1] = 0;
    tensor.values[8 * 2 + 1] = 0.7f;
    auto result = net::postprocess(tensor, input, opts);
    CHECK(result.size() == 1);
    CHECK(result[0].class_id == 3 && result[0].color_id == 1);
    CHECK_NEAR(result[0].points[0][0], 1.0, 1e-9);
    CHECK_NEAR(result[0].points[0][1], 0.5, 1e-9);
    CHECK_NEAR(result[0].points[2][0], 3.0, 1e-9);
    CHECK_NEAR(result[0].points[2][1], 1.5, 1e-9);
    opts.target_color = 0;
    CHECK(net::postprocess(tensor, input, opts).empty());
    opts.target_color = -1;
    tensor.values[13 * 2] = std::numeric_limits<float>::quiet_NaN();
    CHECK(net::postprocess(tensor, input, opts).size() == 1);
    tensor.values[13 * 2 + 1] = -100;
    CHECK(net::postprocess(tensor, input, opts).empty());
    tensor.shape = {1, 22, 2};
    CHECK(rejects([&] { net::postprocess(tensor, input, opts); }));
    tensor = armorOutput(false);
    tensor.values.pop_back();
    CHECK(rejects([&] { net::postprocess(tensor, input, opts); }));

    opts.model = net::ArmorModel::kRobotPilotsV5;
    auto v5 = armorOutput(true);
    result = net::postprocess(v5, input, opts);
    CHECK(result.size() == 1);
    CHECK_NEAR(result[0].confidence, 1.0 / (1.0 + std::exp(-2.0)), 1e-9);
    v5.values[8] = -1000;
    CHECK(net::postprocess(v5, input, opts).empty());
    CHECK(rejects([] { net::elementCount({1, -1}); }));
    CHECK(rejects([] {
      net::elementCount({std::numeric_limits<std::int64_t>::max(), 100});
    }));
    CHECK(rejects([&] { net::validateInputShape({1, 3, 640, 640}, opts); }));
  }

  void testHalf() {
    // 所有有限 binary16 数值必须可往返，包括符号零与次正规数。
    for (unsigned value = 0; value <= 0xffff; ++value) {
      if ((value & 0x7c00) != 0x7c00) {
        CHECK(net::floatToHalf(
                  net::halfToFloat(static_cast<std::uint16_t>(value)))
              == value);
      }
    }
    CHECK(net::floatToHalf(1.00048828125f) == 0x3c00);  // 中点向偶数舍入。
    CHECK(net::floatToHalf(65520.0f) == 0x7c00);
    CHECK(std::isinf(net::halfToFloat(0x7c00)));
    CHECK(std::isnan(net::halfToFloat(
        net::floatToHalf(std::numeric_limits<float>::quiet_NaN()))));
  }

  class FakeEngine final : public net::InferenceEngine {
  public:
    net::Tensor infer(const net::Tensor& input) override {
      if (input.values[0] > 0.9) {
        throw std::runtime_error("injected inference failure");
      }
      auto output = armorOutput(false);
      if (input.values[0] == 0) {
        output.values[7] = 0;
      }
      return output;
    }
  };

  class TestDetector final : public detail::NeuralDetector {
  public:
    explicit TestDetector(Options opts)
        : NeuralDetector(std::move(opts), create) {
    }
    static std::unique_ptr<net::InferenceEngine> create(
        const net::NetworkOptions&) {
      return std::make_unique<FakeEngine>();
    }
  };

  void testProduct() {
    detail::NeuralDetector::Options opts;
    opts.network = options();
    // 临时目录由本测试独占；模型内容由假引擎消费，验证产品生命周期。
    const TemporaryDirectory directory;
    opts.network.model_path = directory.path / "fake.onnx";
    std::ofstream(opts.network.model_path) << "fake";
    TestDetector product(opts);
    Image image;
    image.header.session = 12;
    image.header.sequence = 34;
    image.header.stamp_ns = 56;
    image.header.frame = Frame::kCamera;
    image.width = image.height = 8;
    image.stride_bytes = 24;
    image.format = PixelFormat::kRgb8;
    image.pixels.assign(192, 127);
    CHECK(product.detect(image).status == DataStatus::kInvalid);
    product.init();
    auto result = product.detect(image);
    CHECK(result.status == DataStatus::kValid);
    CHECK(result.header.session == 12 && result.header.sequence == 34
          && result.header.stamp_ns == 56);
    CHECK(result.header.frame == Frame::kCamera);
    CHECK(result.detections.size() == 1);
    CHECK(result.detections[0].keypoints.size() == 4);
    CHECK(result.detections[0].color_id == 1);
    CHECK_NEAR(result.detections[0].bounding_box.width, 4.0, 1e-9);
    image.pixels[0] = 255;
    result = product.detect(image);
    CHECK(result.status == DataStatus::kInvalid && result.detections.empty());
    CHECK(!product.lastError().empty());
    image.pixels[0] = 0;
    result = product.detect(image);
    CHECK(result.status == DataStatus::kValid && result.detections.empty());
    CHECK(product.lastError().empty());
    image.stride_bytes = 0;
    CHECK(product.detect(image).status == DataStatus::kInvalid);
    std::filesystem::remove(opts.network.model_path);
    CHECK(rejects([&] { product.init(); }));
    image.stride_bytes = 24;
    CHECK(product.detect(image).status == DataStatus::kInvalid);
  }

  void testDeployedNormalization() {
    for (const auto* name : {"cuda", "onnxruntime", "openvino", "rune_cuda",
                             "rune_onnxruntime", "rune_openvino"}) {
      const auto config = YAML::LoadFile(
          defaultDetectorConfigPath(name).string());
      net::NetworkOptions opts;
      opts.input_width = 1;
      opts.input_height = 1;
      opts.input_scale = config["input_scale"].as<double>();
      const std::uint8_t pixel[]{255, 128, 0};
      const auto input = net::preprocess({pixel, 1, 1, 3, 3, true}, opts);
      CHECK_NEAR(input.tensor.values[0], 0.0f, 1e-7);
      CHECK_NEAR(input.tensor.values[1], 128.0f / 255.0f, 1e-7);
      CHECK_NEAR(input.tensor.values[2], 1.0f, 1e-7);
    }
    CHECK_NEAR(net::NetworkOptions{}.input_scale, 1.0 / 255.0, 1e-12);
  }

  void testConfiguration() {
    testDeployedNormalization();
    const TemporaryDirectory directory;
    const auto path = directory.path / "config.yaml";
    std::ifstream original(defaultDetectorConfigPath("onnxruntime"));
    const std::string config{std::istreambuf_iterator<char>(original), {}};
    const auto write = [&](const std::string& content) {
      std::ofstream(path) << content;
    };
    const auto replace = [&](const std::string& from, const std::string& to) {
      auto content = config;
      const auto offset = content.find(from);
      if (offset == std::string::npos) {
        throw std::runtime_error("detector test config field missing");
      }
      content.replace(offset, from.size(), to);
      return content;
    };
    write(config);
    auto snapshot = makeDetectorFactory(path);
    write(replace("frequency_hz: 60", "frequency_hz: 120"));
    CHECK(snapshot->createTypedProduct()->getFreq() == 60);
    CHECK(makeDetectorFactory(path)->createTypedProduct()->getFreq() == 120);
    for (const auto& invalid :
         {replace("num_threads: 2", "num_threads: 0"),
          replace("model_format: robotpilots_v8", "model_format: yolo"),
          replace("input_width: 640", "input_width: 8193"),
          replace("input_scale: 0.00392156862745098", "input_scale: 1.1"),
          replace("confidence_threshold: 0.5", "confidence_threshold: .nan"),
          config + "frequency_hz: 120\n", config + "unknown_key: 0\n"}) {
      write(invalid);
      CHECK(rejects([&] { makeDetectorFactory(path); }));
    }
  }

  void testFactories() {
    for (const auto* name : {"cuda", "onnxruntime", "openvino"}) {
      auto factory = makeDetectorFactoryFor(name);
      auto a = factory->createTypedProduct();
      auto b = factory->createTypedProduct();
      CHECK(a.get() != b.get());
      CHECK(dynamic_cast<IDetector*>(a.get()) != nullptr);
      CHECK(a->getFreq() == 60);
      if (std::string(name) == "cuda") {
        CHECK(dynamic_cast<detail::CudaDetector*>(a.get()) != nullptr);
      } else if (std::string(name) == "onnxruntime") {
        CHECK(dynamic_cast<detail::OnnxRuntimeDetector*>(a.get()) != nullptr);
      } else {
        CHECK(dynamic_cast<detail::OpenVinoDetector*>(a.get()) != nullptr);
      }
    }
    auto opts = options();
    opts.confidence_threshold = 1;
    CHECK(rejects([&] { net::validate(opts); }));
    opts = options();
    opts.target_color = 3;
    CHECK(rejects([&] { net::validate(opts); }));
  }
}  // namespace

int main() {
  pure_nav_test::run("armor preprocessing", testPreprocess);
  pure_nav_test::run("RobotPilots armor decoding", testDecode);
  pure_nav_test::run("FP16 conversion", testHalf);
  pure_nav_test::run("neural detector lifecycle", testProduct);
  pure_nav_test::run("detector backend factories", testFactories);
  pure_nav_test::run("network detector config snapshots", testConfiguration);
  return pure_nav_test::summary();
}
