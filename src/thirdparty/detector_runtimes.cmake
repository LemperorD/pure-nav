# 可选机载推理 SDK 接入；使用系统安装或 build/thirdparty/install 下的 SDK。
# AUTO: 找到则启用，缺失则保留明确报错的产品；ON: 缺失时配置失败；OFF: 禁用。
foreach(_backend IN ITEMS TENSORRT ONNXRUNTIME OPENVINO)
    set(PURE_NAV_DETECTOR_${_backend} "AUTO" CACHE STRING "${_backend} detector: AUTO/ON/OFF")
    set_property(CACHE PURE_NAV_DETECTOR_${_backend} PROPERTY STRINGS AUTO ON OFF)
    if(NOT PURE_NAV_DETECTOR_${_backend} MATCHES "^(AUTO|ON|OFF)$")
        message(FATAL_ERROR "PURE_NAV_DETECTOR_${_backend} must be AUTO, ON or OFF")
    endif()
endforeach()

if(NOT PURE_NAV_DETECTOR_TENSORRT STREQUAL "OFF")
    find_package(CUDAToolkit QUIET)
    find_path(PURE_NAV_TENSORRT_INCLUDE_DIR NvInfer.h
        HINTS ${TENSORRT_ROOT} ENV TENSORRT_ROOT
        PATH_SUFFIXES include include/${CMAKE_LIBRARY_ARCHITECTURE})
    find_library(PURE_NAV_TENSORRT_LIBRARY nvinfer
        HINTS ${TENSORRT_ROOT} ENV TENSORRT_ROOT PATH_SUFFIXES lib lib64)
    if(CUDAToolkit_FOUND AND PURE_NAV_TENSORRT_INCLUDE_DIR AND PURE_NAV_TENSORRT_LIBRARY)
        include(CheckCXXSourceCompiles)
        include(CMakePushCheckState)
        cmake_push_check_state(RESET)
        set(CMAKE_REQUIRED_INCLUDES ${PURE_NAV_TENSORRT_INCLUDE_DIR} ${CUDAToolkit_INCLUDE_DIRS})
        check_cxx_source_compiles("#include <NvInferVersion.h>
            #if NV_TENSORRT_MAJOR < 10
            #error TensorRT_10_required
            #endif
            int main() { return 0; }" PURE_NAV_TENSORRT_SUPPORTED)
        cmake_pop_check_state()
        if(PURE_NAV_TENSORRT_SUPPORTED)
            target_compile_definitions(pure_nav_auto_aim PRIVATE PURE_NAV_HAS_TENSORRT=1)
            target_include_directories(pure_nav_auto_aim SYSTEM PRIVATE ${PURE_NAV_TENSORRT_INCLUDE_DIR})
            target_link_libraries(pure_nav_auto_aim PRIVATE ${PURE_NAV_TENSORRT_LIBRARY} CUDA::cudart)
            set(_detector_TENSORRT_FOUND TRUE)
        endif()
    endif()
endif()

if(NOT PURE_NAV_DETECTOR_ONNXRUNTIME STREQUAL "OFF")
    find_path(PURE_NAV_ONNXRUNTIME_INCLUDE_DIR onnxruntime_cxx_api.h
        HINTS ${ONNXRUNTIME_ROOT} ENV ONNXRUNTIME_ROOT
            ${PURE_NAV_THIRDPARTY_PREFIX}/onnxruntime
        PATH_SUFFIXES include include/onnxruntime include/onnxruntime/core/session)
    find_library(PURE_NAV_ONNXRUNTIME_LIBRARY onnxruntime
        HINTS ${ONNXRUNTIME_ROOT} ENV ONNXRUNTIME_ROOT
            ${PURE_NAV_THIRDPARTY_PREFIX}/onnxruntime PATH_SUFFIXES lib lib64)
    if(PURE_NAV_ONNXRUNTIME_INCLUDE_DIR AND PURE_NAV_ONNXRUNTIME_LIBRARY)
        target_compile_definitions(pure_nav_auto_aim PRIVATE PURE_NAV_HAS_ONNXRUNTIME=1)
        target_include_directories(pure_nav_auto_aim SYSTEM PRIVATE ${PURE_NAV_ONNXRUNTIME_INCLUDE_DIR})
        target_link_libraries(pure_nav_auto_aim PRIVATE ${PURE_NAV_ONNXRUNTIME_LIBRARY})
        set(_detector_ONNXRUNTIME_FOUND TRUE)
    endif()
endif()

if(NOT PURE_NAV_DETECTOR_OPENVINO STREQUAL "OFF")
    find_package(OpenVINO QUIET COMPONENTS Runtime
        HINTS ${PURE_NAV_THIRDPARTY_PREFIX}/openvino/cmake)
    if(TARGET openvino::runtime)
        target_compile_definitions(pure_nav_auto_aim PRIVATE PURE_NAV_HAS_OPENVINO=1)
        target_link_libraries(pure_nav_auto_aim PRIVATE openvino::runtime)
        set(_detector_OPENVINO_FOUND TRUE)
    endif()
endif()

foreach(_backend IN ITEMS TENSORRT ONNXRUNTIME OPENVINO)
    if(_detector_${_backend}_FOUND)
        message(STATUS "  Detector ${_backend}: enabled")
    elseif(PURE_NAV_DETECTOR_${_backend} STREQUAL "ON")
        message(FATAL_ERROR "${_backend} detector SDK unavailable; install it under PURE_NAV_THIRDPARTY_PREFIX or set its SDK root")
    else()
        message(STATUS "  Detector ${_backend}: unavailable (init will report an error)")
    endif()
    unset(_detector_${_backend}_FOUND)
endforeach()
unset(_backend)
