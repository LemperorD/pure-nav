#include "hik_driver/hik_driver.hpp"

#include <chrono>
#include <cstring>
#include <sstream>
#include <stdexcept>

#include "log/log.hpp"

#ifdef PURE_NAV_HAS_MVS
#include <MvCameraControl.h>
#endif

namespace pure::driver {
  namespace {
#ifdef PURE_NAV_HAS_MVS
    std::mutex sdk_mutex;
    unsigned sdk_users = 0;
    void check(int result, const char* operation) {
      if (result != MV_OK) {
        std::ostringstream error;
        error << operation << " failed: MVS 0x" << std::hex
              << static_cast<unsigned>(result);
        throw std::runtime_error(error.str());
      }
    }
    void disableAutoGain(void* handle) {
      const int result = MV_CC_SetEnumValue(handle, "GainAuto", 0);
      if (result == MV_OK) {
        return;
      }
      // 有些型号的 GainAuto 缺失、不可用或只读且已关闭，不能仅凭写失败
      // 中断取图；可读且仍开启的自动增益则不能冒充手动配置成功。
      if (result == static_cast<int>(MV_E_GC_ACCESS)
          || result == static_cast<int>(MV_E_GC_NODE_NOT_FOUND)
          || result == static_cast<int>(MV_E_SUPPORT)) {
        MVCC_ENUMVALUE value{};
        const int read = MV_CC_GetEnumValue(handle, "GainAuto", &value);
        if (read == MV_OK && value.nCurValue == 0) {
          PN_LOG_WARN("hik", "GainAuto is already Off; node cannot be written");
          return;
        }
        MV_XML_AccessMode mode = AM_Undefined;
        const int access = MV_XML_GetNodeAccessMode(handle, "GainAuto", &mode);
        if (read != MV_OK
            && ((access == MV_OK && (mode == AM_NI || mode == AM_NA))
                || (result == static_cast<int>(MV_E_GC_NODE_NOT_FOUND)
                    && read == static_cast<int>(MV_E_GC_NODE_NOT_FOUND)))) {
          PN_LOG_WARN("hik",
                      "GainAuto is unavailable on this camera; applying "
                      "manual Gain directly (its setter must succeed)");
          return;
        }
      }
      check(result, "disable auto gain");
    }
    std::string serial(const MV_CC_DEVICE_INFO& info) {
      const auto* text = info.nTLayerType == MV_USB_DEVICE
                           ? info.SpecialInfo.stUsb3VInfo.chSerialNumber
                           : info.SpecialInfo.stGigEInfo.chSerialNumber;
      return {reinterpret_cast<const char*>(text),
              strnlen(reinterpret_cast<const char*>(text), 64)};
    }
    std::string ip(const MV_CC_DEVICE_INFO& info) {
      const auto value = info.SpecialInfo.stGigEInfo.nCurrentIp;
      return std::to_string((value >> 24) & 255) + "."
           + std::to_string((value >> 16) & 255) + "."
           + std::to_string((value >> 8) & 255) + "."
           + std::to_string(value & 255);
    }
#endif
  }  // namespace
  struct HikDriver::Device {
#ifdef PURE_NAV_HAS_MVS
    void* handle{nullptr};
    bool opened{false};
    bool grabbing{false};
    Device() {
      std::lock_guard<std::mutex> lock(sdk_mutex);
      if (sdk_users == 0) {
        check(MV_CC_Initialize(), "initialize MVS SDK");
      }
      ++sdk_users;
    }
    ~Device() {
      if (grabbing) {
        MV_CC_StopGrabbing(handle);
      }
      if (opened) {
        MV_CC_CloseDevice(handle);
      }
      if (handle) {
        MV_CC_DestroyHandle(handle);
      }
      std::lock_guard<std::mutex> lock(sdk_mutex);
      if (--sdk_users == 0) {
        MV_CC_Finalize();
      }
    }
#endif
  };
  HikDriver::HikDriver(HikConfig config) : config_(std::move(config)) {
  }
  HikDriver::~HikDriver() {
    stop();
    release();
  }
  void HikDriver::release() noexcept {
    image_.reset();
    device_.reset();
  }
  void HikDriver::init() {
    std::lock_guard<std::mutex> lock(lifecycle_);
    if (running_ || worker_.joinable()) {
      throw std::logic_error("stop Hik driver before init");
    }
    config_.validate();
    release();
#ifdef PURE_NAV_HAS_MVS
    try {
      device_ = std::make_unique<Device>();
      const auto transport = config_.transport == "usb" ? MV_USB_DEVICE
                                                        : MV_GIGE_DEVICE;
      MV_CC_DEVICE_INFO_LIST list{};
      check(MV_CC_EnumDevices(transport, &list), "enumerate cameras");
      MV_CC_DEVICE_INFO* selected = nullptr;
      uint32_t index = 0;
      for (unsigned i = 0; i < list.nDeviceNum; ++i) {
        auto* info = list.pDeviceInfo[i];
        if (!info || info->nTLayerType != static_cast<unsigned>(transport)) {
          continue;
        }
        if (!config_.serial_number.empty()
            && serial(*info) != config_.serial_number) {
          continue;
        }
        if (!config_.camera_ip.empty() && ip(*info) != config_.camera_ip) {
          continue;
        }
        if (index++ == config_.device_index) {
          selected = info;
          break;
        }
      }
      if (!selected) {
        throw std::runtime_error(
            "no matching Hik camera; check transport, serial_number, "
            "camera_ip, device_index");
      }
      check(MV_CC_CreateHandleWithoutLog(&device_->handle, selected),
            "create camera handle");
      check(MV_CC_OpenDevice(device_->handle), "open camera");
      device_->opened = true;
      auto* handle = device_->handle;
      if (transport == MV_GIGE_DEVICE) {
        const int packet_size = MV_CC_GetOptimalPacketSize(handle);
        if (packet_size > 0) {
          check(MV_CC_SetIntValue(handle, "GevSCPSPacketSize", packet_size),
                "set GigE packet size");
        }
      }
      check(MV_CC_SetEnumValue(handle, "AcquisitionMode", 2),
            "set continuous acquisition");
      check(MV_CC_SetEnumValue(handle, "TriggerMode",
                               config_.trigger_mode ? 1 : 0),
            "set trigger mode");
      if (config_.trigger_mode) {
        check(
            MV_CC_SetEnumValue(handle, "TriggerSource", config_.trigger_source),
            "set trigger source");
        check(MV_CC_SetEnumValue(handle, "TriggerActivation",
                                 config_.trigger_activation),
              "set trigger activation");
      }
      if (!config_.pixel_format.empty()) {
        check(MV_CC_SetEnumValueByString(handle, "PixelFormat",
                                         config_.pixel_format.c_str()),
              "set pixel format");
      }
      check(MV_CC_SetEnumValue(handle, "ExposureAuto", 0),
            "disable auto exposure");
      disableAutoGain(handle);
      check(MV_CC_SetFloatValue(handle, "ExposureTime", config_.exposure_us),
            "set exposure us");
      check(MV_CC_SetFloatValue(handle, "Gain", config_.gain), "set gain");
      check(MV_CC_SetBoolValue(handle, "AcquisitionFrameRateEnable", true),
            "enable frame rate");
      check(MV_CC_SetFloatValue(handle, "AcquisitionFrameRate",
                                config_.frame_rate),
            "set frame rate");
      if (config_.white_balance >= 0) {
        check(MV_CC_SetEnumValue(handle, "BalanceWhiteAuto",
                                 config_.white_balance),
              "set white balance");
      }
      image_ = std::make_unique<HikSharedMemory>(config_.shm_name,
                                                 config_.max_frame_bytes, true);
      frequency_.reset();
      PN_LOG_INFO("hik", "opened camera serial=", serial(*selected),
                  " transport=", config_.transport);
    } catch (...) {
      release();
      throw;
    }
#else
    throw std::runtime_error(
        "Hik driver requires MVS SDK; install /opt/MVS or set "
        "PURE_NAV_MVS_ROOT and rebuild");
#endif
  }
  void HikDriver::start() {
    std::lock_guard<std::mutex> lock(lifecycle_);
    if (running_) {
      return;
    }
    if (!device_ || !image_ || worker_.joinable()) {
      throw std::logic_error("initialize Hik driver before start");
    }
#ifdef PURE_NAV_HAS_MVS
    check(MV_CC_StartGrabbing(device_->handle), "start grabbing");
    device_->grabbing = true;
    frequency_.reset();
    running_ = true;
    try {
      worker_ = std::thread(&HikDriver::run, this);
    } catch (...) {
      running_ = false;
      MV_CC_StopGrabbing(device_->handle);
      device_->grabbing = false;
      throw;
    }
#endif
  }
  void HikDriver::stop() {
    std::lock_guard<std::mutex> lock(lifecycle_);
    running_ = false;
    if (worker_.joinable()) {
      worker_.join();
    }
#ifdef PURE_NAV_HAS_MVS
    if (device_ && device_->grabbing) {
      MV_CC_StopGrabbing(device_->handle);
      device_->grabbing = false;
    }
#endif
  }
  void HikDriver::run() noexcept {
#ifdef PURE_NAV_HAS_MVS
    try {
      std::vector<uint8_t> rgb;
      while (running_) {
        MV_FRAME_OUT frame{};
        const int result = MV_CC_GetImageBuffer(device_->handle, &frame,
                                                config_.timeout_ms);
        if (result == static_cast<int>(MV_E_NODATA)) {
          continue;
        }
        check(result, "get image buffer");
        const auto received_ns =
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now().time_since_epoch())
                .count();
        // 无论转换、分配或发布是否抛异常，都必须释放 SDK 借出的缓冲。
        struct BufferGuard {
          void* handle;
          MV_FRAME_OUT& frame;
          ~BufferGuard() {
            MV_CC_FreeImageBuffer(handle, &frame);
          }
        } guard{device_->handle, frame};
        const auto& source = frame.stFrameInfo;
        const uint64_t size = static_cast<uint64_t>(source.nWidth)
                            * source.nHeight * 3;
        if (!source.nWidth || !source.nHeight || !frame.pBufAddr
            || size > config_.max_frame_bytes) {
          throw std::runtime_error(
              "Hik image exceeds max_frame_bytes or has invalid dimensions");
        }
        rgb.resize(size);
        MV_CC_PIXEL_CONVERT_PARAM_EX convert{};
        convert.nWidth = source.nWidth;
        convert.nHeight = source.nHeight;
        convert.enSrcPixelType = source.enPixelType;
        convert.pSrcData = frame.pBufAddr;
        convert.nSrcDataLen = source.nFrameLen;
        convert.enDstPixelType = PixelType_Gvsp_RGB8_Packed;
        convert.pDstBuffer = rgb.data();
        convert.nDstBufferSize = rgb.size();
        check(MV_CC_ConvertPixelTypeEx(device_->handle, &convert),
              "convert RGB8");
        if (convert.nDstLen != size) {
          throw std::runtime_error("MVS RGB8 output size mismatch");
        }
        HikFrameInfo info;
        info.timestamp_ns = received_ns;
        info.device_ticks = (static_cast<uint64_t>(source.nDevTimeStampHigh)
                             << 32)
                          | source.nDevTimeStampLow;
        info.frame_number = source.nFrameNum;
        info.width = source.nWidth;
        info.height = source.nHeight;
        info.stride = source.nWidth * 3;
        info.data_size = size;
        image_->write(info, rgb.data());
        frequency_.tick();
      }
    } catch (const std::exception& e) {
      PN_LOG_ERROR("hik", "capture stopped: ", e.what());
    }
#endif
    running_ = false;
  }
  core::DriverModule HikDriver::module() const noexcept {
    return core::DriverModule::kHik;
  }
  bool HikDriver::running() const noexcept {
    return running_.load();
  }
  double HikDriver::getFreq() const noexcept {
    return running_ ? frequency_.get() : 0;
  }
  const std::string& HikDriver::sharedMemoryName() const noexcept {
    return config_.shm_name;
  }
}  // namespace pure::driver
