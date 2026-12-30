cmake_minimum_required(VERSION 3.22)

# 仅在本目录内查找与链接 ROS 2（用于将共享内存与处理后的调试数据转发给 RViz2 显示）。
# 仓库其余所有模块保持零 ROS 2 API 依赖。
set(_ros2_hints "")
if(DEFINED ENV{AMENT_PREFIX_PATH} AND NOT "$ENV{AMENT_PREFIX_PATH}" STREQUAL "")
    string(REPLACE ":" ";" _ament_list "$ENV{AMENT_PREFIX_PATH}")
    list(APPEND _ros2_hints ${_ament_list})
endif()
foreach(_distro IN ITEMS jazzy iron humble foxy)
    if(EXISTS "/opt/ros/${_distro}/share/rclcpp/cmake/rclcppConfig.cmake")
        list(APPEND _ros2_hints "/opt/ros/${_distro}")
    endif()
endforeach()
list(REMOVE_DUPLICATES _ros2_hints)

if(NOT _ros2_hints)
    message(STATUS "pure_nav_ros2_bridge: 未检测到 ROS 2 安装，跳过 ROS 2 RViz 转发桥")
    return()
endif()

# 临时追加 ROS 2 搜索前缀，不污染父作用域的 CMAKE_PREFIX_PATH。
set(_saved_prefix_path "${CMAKE_PREFIX_PATH}")
list(APPEND CMAKE_PREFIX_PATH ${_ros2_hints})

find_package(rclcpp QUIET)
find_package(sensor_msgs QUIET)
find_package(nav_msgs QUIET)
find_package(geometry_msgs QUIET)
find_package(visualization_msgs QUIET)
find_package(tf2_msgs QUIET)
find_package(std_msgs QUIET)

set(CMAKE_PREFIX_PATH "${_saved_prefix_path}")

if(NOT (rclcpp_FOUND AND sensor_msgs_FOUND AND nav_msgs_FOUND
        AND geometry_msgs_FOUND AND visualization_msgs_FOUND
        AND tf2_msgs_FOUND AND std_msgs_FOUND))
    message(STATUS "pure_nav_ros2_bridge: 缺少 ROS 2 消息包或 rclcpp，跳过 ROS 2 RViz 转发桥")
    return()
endif()

# 提取命中的 ROS 2 安装根目录用于设置 RPATH，使 ./bin/pure_nav_ros2_bridge 无需手工配置 LD_LIBRARY_PATH。
get_filename_component(_ros2_root "${rclcpp_DIR}/../../.." ABSOLUTE)

add_executable(pure_nav_ros2_bridge
    main.cpp
    shm_bridge.cpp
    shm_bridge.hpp)

target_include_directories(pure_nav_ros2_bridge PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR})

target_link_libraries(pure_nav_ros2_bridge PRIVATE
    pure_nav_core
    pure_nav_config
    pure_nav_log
    yaml-cpp
    rclcpp::rclcpp
    ${sensor_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${visualization_msgs_TARGETS}
    ${tf2_msgs_TARGETS}
    ${std_msgs_TARGETS})

# 放宽 ROS 2 自动生成头文件的 pedantic/shadow 告警，避免污染编译输出。
target_compile_options(pure_nav_ros2_bridge PRIVATE
    -Wno-pedantic -Wno-shadow -Wno-unused-parameter)

target_compile_definitions(pure_nav_ros2_bridge PRIVATE
    PURE_NAV_UI_CONFIG="${PROJECT_SOURCE_DIR}/config/ui.yaml"
    PURE_NAV_LIVOX_CONFIG="${PROJECT_SOURCE_DIR}/config/driver/livox.yaml"
    PURE_NAV_HIK_CONFIG="${PROJECT_SOURCE_DIR}/config/driver/hik.yaml"
    PURE_NAV_SERIAL_CONFIG="${PROJECT_SOURCE_DIR}/config/driver/serial.yaml"
    PURE_NAV_RUN_DIR="${PROJECT_SOURCE_DIR}/run")

if(TARGET pure_nav_livox_driver AND TARGET pure_nav_hik_driver AND TARGET pure_nav_serial_driver)
    target_link_libraries(pure_nav_ros2_bridge PRIVATE
        pure_nav_livox_driver
        pure_nav_hik_driver
        pure_nav_serial_driver
        pure_nav_shared_ring)
    target_compile_definitions(pure_nav_ros2_bridge PRIVATE
        PURE_NAV_ROS2_BRIDGE_WITH_DRIVER_SHM=1)
endif()

find_package(Qt5 QUIET COMPONENTS Core)
if(Qt5Core_FOUND)
    target_link_libraries(pure_nav_ros2_bridge PRIVATE Qt5::Core)
    target_compile_definitions(pure_nav_ros2_bridge PRIVATE
        PURE_NAV_ROS2_BRIDGE_USE_QT_JSON=1)
endif()

set_target_properties(pure_nav_ros2_bridge PROPERTIES
    BUILD_RPATH "${_ros2_root}/lib;${_ros2_root}/lib/x86_64-linux-gnu"
    INSTALL_RPATH "${_ros2_root}/lib;${_ros2_root}/lib/x86_64-linux-gnu")

message(STATUS "pure_nav_ros2_bridge: 已启用 ROS 2 RViz2 转发桥 (bin/pure_nav_ros2_bridge, ROS2=${_ros2_root})")
