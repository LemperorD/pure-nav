# 与其它可选 SDK 一样，允许系统安装及 autoBuild 管理的安装前缀。
# 仅在启用 MuJoCo 哨兵仿真时探测，缺少图形依赖时保留无窗口测试。
if(PURE_NAV_THIRDPARTY_PREFIX)
    list(PREPEND CMAKE_PREFIX_PATH "${PURE_NAV_THIRDPARTY_PREFIX}")
endif()
find_package(Qt5 5.10 QUIET COMPONENTS Widgets)
find_package(OpenGL QUIET COMPONENTS EGL)
if(TARGET Qt5::Widgets AND TARGET OpenGL::EGL)
    add_library(pure_nav_sentry_graphics INTERFACE)
    target_link_libraries(pure_nav_sentry_graphics INTERFACE Qt5::Widgets OpenGL::EGL)
endif()
