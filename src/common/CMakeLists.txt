# ============================================================================
# common —— 通用基础设施（所有模块的公共依赖）
#
# 本文件在 src 下一级收口，独立子模块通过 add_subdirectory 引入：
#   type_alias/   纯头文件（INTERFACE 库）
#   common_libs/  通用算法库（STATIC 库）
#   bspline/      通用二维 B 样条优化库（STATIC 库，仅依赖 Eigen）
#   ring_buffer/  进程内环与 POSIX 共享内存广播环
# ============================================================================

add_subdirectory(bspline)

# --- type_alias：全局类型别名 / 单位约定 / 枚举，纯头文件，无 .cpp -------------
add_library(pure_nav_type_alias INTERFACE)

target_include_directories(pure_nav_type_alias INTERFACE
    "${CMAKE_CURRENT_SOURCE_DIR}/type_alias")

# --- common_libs：通用算法库（滤波器、数学工具等） ----------------------------
# 新增 .cpp 时，把文件名加进下面的源文件列表。
add_library(pure_nav_common_libs STATIC
    common_libs/src/filters.cpp)

target_include_directories(pure_nav_common_libs PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/common_libs/include")

# Threads::Threads 挂在 common_libs 上并对外传递，全项目都能拿到 -pthread
target_link_libraries(pure_nav_common_libs
    PUBLIC
        pure_nav_type_alias
        Threads::Threads)

add_subdirectory(ring_buffer)

# --- ring_buffer：进程内固定容量 FIFO ---------------------------------------
add_library(pure_nav_ring_buffer STATIC
    ring_buffer/ring_buffer.cpp)

target_include_directories(pure_nav_ring_buffer PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/ring_buffer")
target_compile_features(pure_nav_ring_buffer PUBLIC cxx_std_17)
