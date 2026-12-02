#include <cstdint>
#include <fstream>
#include <iostream>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <string>

#include "autoaim_common/detector/neural_product.hpp"
#include "test_check.hpp"

namespace {
  void testInference(int argc, char** argv) {
    using namespace pure::autoaim;
    using namespace pure::core;
    detail::NeuralDetector::Options options;
    options.network.model_path = argv[2];
    const std::string backend = argv[1];
    const std::string format = argv[3];
    options.network.input_scale = std::stod(argv[4]);
    if (format == "v5") {
      options.network.model = detector::ArmorModel::kRobotPilotsV5;
      options.network.input_height = 640;
    } else if (format == "rune") {
      options.network.model = detector::ArmorModel::kRobotPilotsRuneV8;
    } else if (format != "v8") {
      throw std::invalid_argument("format must be v5, v8 or rune");
    }
    std::unique_ptr<detail::NeuralDetector> product;
    if (backend == "cuda") {
      product = std::make_unique<detail::CudaDetector>(options);
    } else if (backend == "onnxruntime") {
      product = std::make_unique<detail::OnnxRuntimeDetector>(options);
    } else if (backend == "openvino") {
      product = std::make_unique<detail::OpenVinoDetector>(options);
    } else {
      throw std::invalid_argument(
          "backend must be cuda, onnxruntime or openvino");
    }
    product->init();
    Image image;
    image.header.frame = Frame::kCamera;
    image.header.session = 10;
    image.header.sequence = 20;
    image.header.stamp_ns = 30;
    image.format = PixelFormat::kRgb8;
    image.width = 640;
    image.height = 480;
    if (argc == 8) {
      image.width = static_cast<std::uint32_t>(std::stoul(argv[6]));
      image.height = static_cast<std::uint32_t>(std::stoul(argv[7]));
      std::ifstream file(argv[5], std::ios::binary);
      if (!file) {
        throw std::runtime_error("cannot read RGB image");
      }
      image.pixels.assign(std::istreambuf_iterator<char>(file), {});
    } else {
      image.pixels.assign(
          static_cast<std::size_t>(image.width) * image.height * 3, 0);
    }
    image.stride_bytes = image.width * 3;
    if (image.pixels.size()
        != static_cast<std::size_t>(image.stride_bytes) * image.height) {
      throw std::invalid_argument(
          "raw image dimensions do not match byte count");
    }
    for (int i = 0; i < 2; ++i) {
      const auto result = product->detect(image);
      if (result.status != DataStatus::kValid) {
        throw std::runtime_error(product->lastError());
      }
      CHECK(result.header.session == 10 && result.header.sequence == 20
            && result.header.stamp_ns == 30);
      for (const auto& detection : result.detections) {
        CHECK(detection.keypoints.size() == (format == "rune" ? 5 : 4));
        CHECK(detection.class_id >= 0
              && detection.class_id <= (format == "rune" ? 2 : 8));
        CHECK(format == "rune"
                  ? detection.color_id == -1
                  : detection.color_id >= 0 && detection.color_id <= 2);
        CHECK(detection.kind
              == (format == "rune" ? DetectionKind::kRune
                                   : DetectionKind::kArmor));
        CHECK(detection.confidence >= 0.5 && detection.confidence <= 1);
      }
      std::cout << backend << " frame " << i << ": " << result.detections.size()
                << " targets\n";
      if (argc == 8) {
        CHECK(!result.detections.empty());
      }
    }
    image.pixels.clear();
    CHECK(product->detect(image).status == DataStatus::kInvalid);
  }
}  // namespace

int main(int argc, char** argv) {
  if (argc != 5 && argc != 8) {
    std::cerr
        << "usage: test_armor_inference backend model v5|v8|rune input_scale "
           "[image.rgb width height]\n";
    return 2;
  }
  try {
    testInference(argc, argv);
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return pure_nav_test::summary();
}
