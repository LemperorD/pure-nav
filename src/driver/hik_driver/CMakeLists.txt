add_library(pure_nav_hik_driver STATIC
    src/config.cpp src/hik_driver.cpp src/hik_shared_memory.cpp)
target_include_directories(pure_nav_hik_driver PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(pure_nav_hik_driver PUBLIC pure_nav_driver_support PRIVATE pure_nav_config)
target_compile_definitions(pure_nav_hik_driver PRIVATE
    PURE_NAV_HIK_CONFIG_DIR="${PROJECT_SOURCE_DIR}/config/driver")
set(PURE_NAV_MVS_ROOT "/opt/MVS" CACHE PATH "海康 MVS SDK 安装目录")
find_path(PURE_NAV_MVS_INCLUDE MvCameraControl.h HINTS "${PURE_NAV_MVS_ROOT}/include")
find_library(PURE_NAV_MVS_LIBRARY NAMES MvCameraControl
    HINTS "${PURE_NAV_MVS_ROOT}/lib/64" "${PURE_NAV_MVS_ROOT}/lib/aarch64"
          "${PURE_NAV_MVS_ROOT}/lib/armhf")
if(PURE_NAV_MVS_INCLUDE AND PURE_NAV_MVS_LIBRARY)
    target_include_directories(pure_nav_hik_driver SYSTEM PRIVATE ${PURE_NAV_MVS_INCLUDE})
    target_link_libraries(pure_nav_hik_driver PRIVATE ${PURE_NAV_MVS_LIBRARY})
    target_compile_definitions(pure_nav_hik_driver PRIVATE PURE_NAV_HAS_MVS=1)
    message(STATUS "  hik_driver              : 已接入 MVS (${PURE_NAV_MVS_LIBRARY})")
else()
    message(STATUS "  hik_driver              : 未找到 MVS，init() 将明确报错；共享内存工具仍可使用")
endif()
