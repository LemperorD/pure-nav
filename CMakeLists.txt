# pure-nav
cmake_minimum_required(VERSION 3.22)
project(pure_nav
    VERSION     0.1.0
    DESCRIPTION "RoboMaster sentry navigation system"
    LANGUAGES   CXX)

# 语言标准
set(CMAKE_CXX_STANDARD          17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS        OFF)

# Ubuntu 默认生成 PIE 可执行文件，静态库必须带 -fPIC 才能链接进去
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# 生成 build/compile_commands.json，供 clangd / IDE 使用
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# 输出目录：应用放 bin/，手动工具放 bin/tools/，测试放 bin/test/，库放 build/lib/
set(PURE_NAV_BIN_DIR "${CMAKE_CURRENT_SOURCE_DIR}/bin" CACHE PATH "可执行文件输出目录")

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${PURE_NAV_BIN_DIR}")
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")

# 多配置生成器（Ninja Multi-Config / Xcode / MSVC）需要逐配置设置
foreach(_cfg IN ITEMS DEBUG RELEASE RELWITHDEBINFO MINSIZEREL)
    set(CMAKE_RUNTIME_OUTPUT_DIRECTORY_${_cfg} "${PURE_NAV_BIN_DIR}")
    set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY_${_cfg} "${CMAKE_BINARY_DIR}/lib")
    set(CMAKE_LIBRARY_OUTPUT_DIRECTORY_${_cfg} "${CMAKE_BINARY_DIR}/lib")
endforeach()
unset(_cfg)

function(pure_nav_set_executable_output_directory target subdirectory)
    set_target_properties("${target}" PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${PURE_NAV_BIN_DIR}/${subdirectory}")
    foreach(_config IN ITEMS Debug Release RelWithDebInfo MinSizeRel ${CMAKE_CONFIGURATION_TYPES})
        string(TOUPPER "${_config}" _config_upper)
        set_target_properties("${target}" PROPERTIES
            RUNTIME_OUTPUT_DIRECTORY_${_config_upper} "${PURE_NAV_BIN_DIR}/${subdirectory}")
    endforeach()
endfunction()

# 等全部子目录创建目标后统一分流测试程序，兼容独立模式的提前 return()。
function(pure_nav_set_test_output_directory directory)
    get_property(_targets DIRECTORY "${directory}" PROPERTY BUILDSYSTEM_TARGETS)
    foreach(_target IN LISTS _targets)
        get_target_property(_type "${_target}" TYPE)
        if(_type STREQUAL "EXECUTABLE" AND _target MATCHES "test")
            pure_nav_set_executable_output_directory("${_target}" test)
        endif()
    endforeach()
    get_property(_subdirectories DIRECTORY "${directory}" PROPERTY SUBDIRECTORIES)
    foreach(_subdirectory IN LISTS _subdirectories)
        pure_nav_set_test_output_directory("${_subdirectory}")
    endforeach()
endfunction()
cmake_language(DEFER CALL pure_nav_set_test_output_directory "${CMAKE_CURRENT_SOURCE_DIR}")

# 单配置生成器默认 Release；调试请 -DCMAKE_BUILD_TYPE=Debug
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE "Release" CACHE STRING "构建类型" FORCE)
    set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS
        Debug Release RelWithDebInfo MinSizeRel)
endif()

# 选项
option(PURE_NAV_BUILD_TESTS        "构建 src/test 下的单元测试"     ON)
option(PURE_NAV_WARNINGS_AS_ERRORS "把编译警告当作错误 (-Werror)"   OFF)

# enable_testing() 必须出现在顶层目录，否则 ctest 在构建根目录看不到任何测试
if(PURE_NAV_BUILD_TESTS)
    enable_testing()
endif()

find_package(Threads REQUIRED)

add_subdirectory(src/core)
add_subdirectory(src/common/config)
add_subdirectory(src/common/geometry)
add_subdirectory(src/navigation/nav_common/maps)

# 编译警告
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    add_compile_options(-Wall -Wextra -Wpedantic -Wshadow)
elseif(MSVC)
    add_compile_options(/W4)
endif()

if(PURE_NAV_WARNINGS_AS_ERRORS)
    if(MSVC)
        add_compile_options(/WX)
    else()
        add_compile_options(-Werror)
    endif()
endif()

add_subdirectory(src/common/log)

option(PURE_NAV_BUILD_IMU_CALIBRATION "构建纯 C++ IMU 六面标定工具" ON)
if(PURE_NAV_BUILD_IMU_CALIBRATION)
    add_subdirectory(src/utils/calibration/imu_calibration)
endif()

# 各独立验证模式互斥；默认构建当前已有实现的全部模块。
option(PURE_NAV_APP_ONLY "仅构建应用运行状态、总入口和测试" OFF)
option(PURE_NAV_SIMULATION_ONLY "仅构建仿真模块、进程入口及测试" OFF)
option(PURE_NAV_DRIVER_ONLY "仅构建驱动、共享内存和进程入口" OFF)
option(PURE_NAV_SLAM_ONLY "构建导航算法与入口，不接入硬件 SDK" OFF)
option(PURE_NAV_MOTION_ONLY "仅构建规划、控制工厂及测试" OFF)
option(PURE_NAV_STANDALONE "构建不依赖硬件 SDK 的导航与基础模块" OFF)

set(_mode_count 0)
foreach(_mode IN ITEMS PURE_NAV_APP_ONLY PURE_NAV_SIMULATION_ONLY PURE_NAV_DRIVER_ONLY PURE_NAV_SLAM_ONLY
                       PURE_NAV_MOTION_ONLY PURE_NAV_STANDALONE)
    if(${_mode})
        math(EXPR _mode_count "${_mode_count} + 1")
    endif()
endforeach()
if(_mode_count GREATER 1)
    message(FATAL_ERROR "构建模式只能启用一个；请关闭缓存中其他 *_ONLY/STANDALONE 选项")
endif()
unset(_mode)
unset(_mode_count)

add_subdirectory(src/ui)

if(PURE_NAV_APP_ONLY)
    add_subdirectory(src/app)
    return()
endif()

if(PURE_NAV_SIMULATION_ONLY)
    add_subdirectory(src/simulation)
    add_subdirectory(src/app)
    return()
endif()

if(PURE_NAV_DRIVER_ONLY)
    add_subdirectory(src/thirdparty)
    add_subdirectory(src/driver)
    add_subdirectory(src/app)
    if(PURE_NAV_BUILD_TESTS)
        add_executable(test_livox_driver src/test/test_driver/test_livox_driver.cpp)
        target_include_directories(test_livox_driver PRIVATE src/test/test_common)
        target_link_libraries(test_livox_driver PRIVATE pure_nav_livox_driver)
        add_test(NAME test_livox_driver COMMAND test_livox_driver)
    endif()
    return()
endif()

if(PURE_NAV_MOTION_ONLY)
    add_subdirectory(src/common/bspline)
    add_subdirectory(src/navigation/perception/grid_esdf)
    add_subdirectory(src/navigation/nav_common/planner)
    add_subdirectory(src/navigation/nav_common/controller)
    if(PURE_NAV_BUILD_TESTS)
        add_subdirectory(src/navigation/nav_common/test)
    endif()
    return()
endif()

add_subdirectory(src)

message(STATUS "pure-nav ${PROJECT_VERSION}: C++${CMAKE_CXX_STANDARD}, ${CMAKE_BUILD_TYPE}")
message(STATUS "应用：${PURE_NAV_BIN_DIR}；工具：${PURE_NAV_BIN_DIR}/tools；测试：${PURE_NAV_BIN_DIR}/test；静态库：${CMAKE_BINARY_DIR}/lib")
