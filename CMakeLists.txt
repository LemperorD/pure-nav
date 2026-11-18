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

# 输出目录：可执行文件统一放 bin/，静态库放 build/lib/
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

# App runtime and supervisor without hardware, PCL or the legacy simulation.
option(PURE_NAV_APP_ONLY "仅构建应用运行时、总入口和测试" OFF)
if(PURE_NAV_APP_ONLY)
    add_subdirectory(src/app)
    return()
endif()

# 独立构建真实驱动进程，避免导航与图形依赖。
option(PURE_NAV_DRIVER_ONLY "仅构建驱动、共享内存和进程入口" OFF)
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

# Build native SLAM products independently of legacy simulation/hardware modules.
option(PURE_NAV_SLAM_ONLY "仅构建 SLAM 产品、工厂入口和测试" OFF)
if(PURE_NAV_SLAM_ONLY)
    add_subdirectory(src/navigation/nav_common/slam)
    add_subdirectory(src/common/bspline)
    add_subdirectory(src/navigation/nav_common/planner)
    add_subdirectory(src/navigation/nav_common/controller)
    add_subdirectory(src/navigation/nav_common/perception)
    add_subdirectory(src/navigation/nav_common/decision)
    add_subdirectory(src/navigation)
    if(PURE_NAV_BUILD_TESTS)
        add_subdirectory(src/navigation/nav_common/test)
    endif()
    add_subdirectory(src/app)
    return()
endif()

# Factory products can be validated without hardware or SLAM dependencies.
option(PURE_NAV_MOTION_ONLY "仅构建规划、控制工厂及测试" OFF)
if(PURE_NAV_MOTION_ONLY)
    add_subdirectory(src/common/bspline)
    add_subdirectory(src/navigation/nav_common/planner)
    add_subdirectory(src/navigation/nav_common/controller)
    if(PURE_NAV_BUILD_TESTS)
        add_subdirectory(src/navigation/nav_common/test)
    endif()
    return()
endif()

# Standalone migration build: no ROS, OpenCV, hardware SDK or GUI required.
option(PURE_NAV_STANDALONE "仅构建无 ROS 导航与仿真" OFF)
if(PURE_NAV_STANDALONE)
    add_subdirectory(src/common/bspline)
    find_package(Threads REQUIRED)
    add_subdirectory(src/navigation/nav_common/perception)
    add_subdirectory(src/odometry)
    add_subdirectory(src/navigation/nav_common/planner)
    add_subdirectory(src/navigation/nav_common/controller)
    add_subdirectory(src/navigation/nav_common/decision)
    add_subdirectory(src/navigation)
    add_subdirectory(src/sim)
    add_subdirectory(src/app)
    if(PURE_NAV_BUILD_TESTS)
        add_subdirectory(src/test/navigation)
    endif()
    return()
endif()

# 外部依赖
find_package(OpenCV REQUIRED)
find_package(Threads REQUIRED)

# 源码
add_subdirectory(src)

# 配置摘要
message(STATUS "")
message(STATUS "=================== pure-nav 配置摘要 ===================")
message(STATUS "  版本           : ${PROJECT_VERSION}")
message(STATUS "  C++ 标准       : C++${CMAKE_CXX_STANDARD}")
message(STATUS "  构建类型       : ${CMAKE_BUILD_TYPE}${CMAKE_CONFIGURATION_TYPES}")
message(STATUS "  编译器         : ${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION}")
message(STATUS "  可执行输出     : ${PURE_NAV_BIN_DIR}")
message(STATUS "  OpenCV         : ${OpenCV_VERSION}")
message(STATUS "  静态/共享库输出: ${CMAKE_BINARY_DIR}/lib")
message(STATUS "  构建测试       : ${PURE_NAV_BUILD_TESTS}")
message(STATUS "=========================================================")
message(STATUS "")
