#include "debug_image.hpp"

#include <jpeglib.h>

#include <algorithm>
#include <csetjmp>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <vector>

namespace pure::ui {
  namespace {
    struct JpegError {
      jpeg_error_mgr base;
      std::jmp_buf jump;
    };
    void jpegError(j_common_ptr info) {
      auto* error = reinterpret_cast<JpegError*>(info->err);
      std::longjmp(error->jump, 1);
    }
    std::string base64(const unsigned char* bytes, std::size_t size) {
      constexpr char alphabet[] =
          "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
      std::string out;
      out.reserve((size + 2) / 3 * 4);
      for (std::size_t i = 0; i < size; i += 3) {
        const unsigned value = (unsigned(bytes[i]) << 16)
                             | (i + 1 < size ? unsigned(bytes[i + 1]) << 8 : 0)
                             | (i + 2 < size ? bytes[i + 2] : 0);
        out += alphabet[(value >> 18) & 63];
        out += alphabet[(value >> 12) & 63];
        out += i + 1 < size ? alphabet[(value >> 6) & 63] : '=';
        out += i + 2 < size ? alphabet[value & 63] : '=';
      }
      return out;
    }
    struct Destination {
      unsigned char* bytes{nullptr};
      unsigned long size{0};
      ~Destination() {
        std::free(bytes);
      }
    };
  }  // namespace
  std::string encodeDebugImage(const core::Image& image,
                               std::size_t* encoded_width,
                               std::size_t* encoded_height) {
    const auto clear_size = [&] {
      if (encoded_width) {
        *encoded_width = 0;
      }
      if (encoded_height) {
        *encoded_height = 0;
      }
    };
    const auto width = std::size_t(image.width),
               height = std::size_t(image.height);
    const bool mono = image.format == core::PixelFormat::kMono8;
    if (!mono && image.format != core::PixelFormat::kRgb8
        && image.format != core::PixelFormat::kBgr8) {
      clear_size();
      return {};
    }
    const std::size_t channels = mono ? 1 : 3;
    if (!width || !height || width > 16384 || height > 16384
        || image.stride_bytes < width * channels
        || image.pixels.size() < std::size_t(image.stride_bytes) * height) {
      clear_size();
      return {};
    }
    const double scale = std::min(1., 1280. / std::max(width, height));
    const auto out_width = std::max<std::size_t>(1, width * scale);
    const auto out_height = std::max<std::size_t>(1, height * scale);
    if (encoded_width) {
      *encoded_width = out_width;
    }
    if (encoded_height) {
      *encoded_height = out_height;
    }
    std::vector<unsigned char> row(out_width * channels);
    // 会被 libjpeg 修改的状态放在堆上，longjmp 后仍可安全回收。
    auto compressor = std::make_unique<jpeg_compress_struct>();
    auto destination = std::make_unique<Destination>();
    JpegError error{};
    compressor->err = jpeg_std_error(&error.base);
    error.base.error_exit = jpegError;
    if (setjmp(error.jump)) {
      jpeg_destroy_compress(compressor.get());
      clear_size();
      return {};
    }
    jpeg_create_compress(compressor.get());
    jpeg_mem_dest(compressor.get(), &destination->bytes, &destination->size);
    compressor->image_width = out_width;
    compressor->image_height = out_height;
    compressor->input_components = channels;
    compressor->in_color_space = mono ? JCS_GRAYSCALE : JCS_RGB;
    jpeg_set_defaults(compressor.get());
    jpeg_set_quality(compressor.get(), 80, TRUE);
    jpeg_start_compress(compressor.get(), TRUE);
    while (compressor->next_scanline < out_height) {
      const auto y = std::size_t(compressor->next_scanline) * height
                   / out_height;
      const auto* source = image.pixels.data() + y * image.stride_bytes;
      for (std::size_t x = 0; x < out_width; ++x) {
        const auto sx = x * width / out_width;
        for (std::size_t c = 0; c < channels; ++c) {
          row[x * channels + c] =
              source[sx * channels
                     + (image.format == core::PixelFormat::kBgr8 ? 2 - c : c)];
        }
      }
      JSAMPROW pixels = row.data();
      jpeg_write_scanlines(compressor.get(), &pixels, 1);
    }
    jpeg_finish_compress(compressor.get());
    jpeg_destroy_compress(compressor.get());
    if (destination->size > 4 * 1024 * 1024) {
      clear_size();
      return {};
    }
    return "data:image/jpeg;base64,"
         + base64(destination->bytes, destination->size);
  }
}  // namespace pure::ui
