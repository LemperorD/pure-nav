// 仅由测试子进程 LD_PRELOAD；生产驱动始终链接真实 MVS。
#include <MvCameraControl.h>

#include <chrono>
#include <cstdlib>
#include <cstring>
#include <thread>

namespace {
  bool opened = false, grabbing = false, borrowed = false;
  int handle_token = 1;
  unsigned sequence = 0;
  unsigned char raw[65 * 48];
  bool fail(const char* operation) {
    const auto* mode = std::getenv("PURE_NAV_MVS_TEST_FAIL");
    return mode && std::strcmp(mode, operation) == 0;
  }
}  // namespace
extern "C" {
int MV_CC_Initialize() {
  return MV_OK;
}
int MV_CC_Finalize() {
  if (opened || grabbing || borrowed) {
    std::_Exit(99);
  }
  return MV_OK;
}
int MV_CC_EnumDevices(unsigned int transport, MV_CC_DEVICE_INFO_LIST* list) {
  static MV_CC_DEVICE_INFO info{};
  std::memset(list, 0, sizeof(*list));
  if (!fail("no_device")) {
    info.nTLayerType = transport;
    if (transport == MV_USB_DEVICE) {
      std::memcpy(info.SpecialInfo.stUsb3VInfo.chSerialNumber, "TEST_HIK_01",
                  12);
    } else {
      std::memcpy(info.SpecialInfo.stGigEInfo.chSerialNumber, "TEST_HIK_01",
                  12);
      info.SpecialInfo.stGigEInfo.nCurrentIp = 0xc0a80164;
    }
    list->nDeviceNum = 1;
    list->pDeviceInfo[0] = &info;
  }
  return MV_OK;
}
int MV_CC_CreateHandleWithoutLog(void** handle, const MV_CC_DEVICE_INFO*) {
  *handle = &handle_token;
  return MV_OK;
}
int MV_CC_DestroyHandle(void*) {
  return MV_OK;
}
int MV_CC_OpenDevice(void*, unsigned int, unsigned short) {
  opened = true;
  return MV_OK;
}
int MV_CC_CloseDevice(void*) {
  opened = false;
  return MV_OK;
}
int MV_CC_SetEnumValue(void*, const char* key, unsigned int) {
  if (std::strcmp(key, "GainAuto") == 0) {
    if (fail("gain_auto_absent")) {
      return static_cast<int>(MV_E_GC_NODE_NOT_FOUND);
    }
    if (fail("gain_auto_unavailable") || fail("gain_auto_off")
        || fail("gain_auto_on") || fail("gain_auto_writable_error")
        || fail("gain_manual_fail")) {
      return static_cast<int>(MV_E_GC_ACCESS);
    }
  }
  return MV_OK;
}
int MV_CC_GetEnumValue(void*, const char*, MVCC_ENUMVALUE* value) {
  if (fail("gain_auto_absent")) {
    return static_cast<int>(MV_E_GC_NODE_NOT_FOUND);
  }
  if (fail("gain_auto_unavailable") || fail("gain_manual_fail")) {
    return static_cast<int>(MV_E_GC_ACCESS);
  }
  value->nCurValue = fail("gain_auto_off") ? 0 : 2;
  return MV_OK;
}
int MV_XML_GetNodeAccessMode(void*, const char*, MV_XML_AccessMode* mode) {
  *mode = fail("gain_auto_absent")                                    ? AM_NI
        : (fail("gain_auto_unavailable") || fail("gain_manual_fail")) ? AM_NA
        : fail("gain_auto_writable_error")                            ? AM_RW
                                                                      : AM_RO;
  return MV_OK;
}
int MV_CC_SetEnumValueByString(void*, const char*, const char*) {
  return MV_OK;
}
int MV_CC_SetFloatValue(void*, const char* key, float) {
  if (fail("gain_manual_fail") && std::strcmp(key, "Gain") == 0) {
    return static_cast<int>(MV_E_GC_ACCESS);
  }
  return fail("configure") ? static_cast<int>(MV_E_PARAMETER) : MV_OK;
}
int MV_CC_SetBoolValue(void*, const char*, bool) {
  return MV_OK;
}
int MV_CC_GetOptimalPacketSize(void*) {
  return 1500;
}
int MV_CC_SetIntValue(void*, const char*, unsigned int) {
  return MV_OK;
}
int MV_CC_StartGrabbing(void*) {
  grabbing = true;
  return MV_OK;
}
int MV_CC_StopGrabbing(void*) {
  grabbing = false;
  return MV_OK;
}
int MV_CC_GetImageBuffer(void*, MV_FRAME_OUT* frame, unsigned int) {
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  if (fail("timeout")) {
    return static_cast<int>(MV_E_NODATA);
  }
  if (borrowed) {
    std::_Exit(98);
  }
  *frame = {};
  frame->pBufAddr = raw;
  auto& info = frame->stFrameInfo;
  info.nWidth = 65;
  info.nHeight = 48;
  info.nFrameLen = sizeof(raw);
  info.enPixelType = PixelType_Gvsp_BayerRG8;
  info.nFrameNum = ++sequence;
  info.nDevTimeStampLow = sequence * 1000;
  borrowed = true;
  return MV_OK;
}
int MV_CC_FreeImageBuffer(void*, MV_FRAME_OUT*) {
  borrowed = false;
  return MV_OK;
}
int MV_CC_ConvertPixelTypeEx(void*, MV_CC_PIXEL_CONVERT_PARAM_EX* p) {
  if (fail("convert")) {
    return static_cast<int>(MV_E_PARAMETER);
  }
  if (!borrowed || p->nWidth != 65 || p->nHeight != 48
      || p->nDstBufferSize < 65 * 48 * 3
      || p->enDstPixelType != PixelType_Gvsp_RGB8_Packed
      || p->enSrcPixelType != PixelType_Gvsp_BayerRG8) {
    std::_Exit(97);
  }
  for (unsigned y = 0; y < 48; ++y) {
    for (unsigned x = 0; x < 65; ++x) {
      auto* pixel = p->pDstBuffer + (y * 65 + x) * 3;
      pixel[0] = x < 32 ? 255 : 0;
      pixel[1] = x >= 32 ? 255 : 0;
      pixel[2] = y >= 24 ? 255 : 0;
    }
  }
  p->nDstLen = 65 * 48 * 3;
  return MV_OK;
}
}
