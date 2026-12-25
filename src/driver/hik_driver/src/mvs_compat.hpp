#pragma once

#include <MvCameraControl.h>

// MVS 4.5 的头文件缺少该定义，沿用新版 MvErrorDefine.h 的节点缺失错误码。
#ifndef MV_E_GC_NODE_NOT_FOUND
#define MV_E_GC_NODE_NOT_FOUND 0x80000109U
#endif
