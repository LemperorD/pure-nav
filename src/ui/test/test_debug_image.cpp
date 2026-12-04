// clang-format off
#include <cstddef>
#include <cstdio>
#include <iostream>
#include <stdexcept>
#include <vector>

#include <jpeglib.h>  // libjpeg requires size_t and FILE from headers above.

// clang-format on

#include "autoaim_snapshot.hpp"
#include "debug_image.hpp"

namespace {
  void check(bool valid) {
    if (!valid) {
      throw std::runtime_error("invalid debug image encoding");
    }
  }
  void verify(const pure::core::Image& input, unsigned width, unsigned height,
              bool mono) {
    const auto url = pure::ui::encodeDebugImage(input);
    const std::string prefix = "data:image/jpeg;base64,";
    check(url.rfind(prefix, 0) == 0);
    const std::string alphabet =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::vector<unsigned char> bytes;
    unsigned value = 0, bits = 0;
    for (char c : url.substr(prefix.size())) {
      if (c == '=') {
        break;
      }
      const auto n = alphabet.find(c);
      check(n != std::string::npos);
      value = (value << 6) | unsigned(n);
      bits += 6;
      if (bits >= 8) {
        bits -= 8;
        bytes.push_back((value >> bits) & 255);
      }
    }
    jpeg_decompress_struct decoder{};
    jpeg_error_mgr error{};
    decoder.err = jpeg_std_error(&error);
    jpeg_create_decompress(&decoder);
    jpeg_mem_src(&decoder, bytes.data(), bytes.size());
    check(jpeg_read_header(&decoder, TRUE) == JPEG_HEADER_OK);
    check(decoder.image_width == width && decoder.image_height == height);
    decoder.out_color_space = JCS_RGB;
    jpeg_start_decompress(&decoder);
    std::vector<unsigned char> row(width * 3);
    while (decoder.output_scanline < height) {
      JSAMPROW ptr = row.data();
      jpeg_read_scanlines(&decoder, &ptr, 1);
      // 所有源像素为蓝色或灰度；检查通道顺序和行尾填充没有混入图像。
      check(mono ? (row[0] > 115 && row[0] < 125 && row[1] == row[0])
                 : (row[0] < 8 && row[1] < 8 && row[2] > 245));
    }
    jpeg_finish_decompress(&decoder);
    jpeg_destroy_decompress(&decoder);
  }
}  // namespace
int main() {
  try {
    using namespace pure::core;
    Image image;
    image.width = 32;
    image.height = 24;
    image.stride_bytes = 32 * 3 + 8;
    image.format = PixelFormat::kBgr8;
    image.pixels.resize(image.stride_bytes * image.height, 99);
    for (unsigned y = 0; y < image.height; ++y) {
      for (unsigned x = 0; x < image.width; ++x) {
        auto* p = image.pixels.data() + y * image.stride_bytes + x * 3;
        p[0] = 255;
        p[1] = 0;
        p[2] = 0;
      }
    }
    verify(image, 32, 24, false);
    image.format = PixelFormat::kRgb8;
    for (unsigned y = 0; y < image.height; ++y) {
      for (unsigned x = 0; x < image.width; ++x) {
        auto* p = image.pixels.data() + y * image.stride_bytes + x * 3;
        p[0] = 0;
        p[2] = 255;
      }
    }
    verify(image, 32, 24, false);
    image.format = PixelFormat::kMono8;
    image.width = 2560;
    image.height = 1440;
    image.stride_bytes = 2560;
    image.pixels.assign(image.stride_bytes * image.height, 120);
    verify(image, 1280, 720, true);
    image.pixels.pop_back();
    check(pure::ui::encodeDebugImage(image).empty());
    image.pixels.clear();
    check(pure::ui::encodeDebugImage(image).empty());
    image.width = 0;
    check(pure::ui::encodeDebugImage(image).empty());
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
