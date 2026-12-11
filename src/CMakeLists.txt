# 默认构建已实现的模块；离线导航模式不接入硬件或图形依赖。
if(NOT PURE_NAV_SLAM_ONLY AND NOT PURE_NAV_STANDALONE)
    add_subdirectory(thirdparty)
endif()

add_subdirectory(common)

if(NOT PURE_NAV_SLAM_ONLY AND NOT PURE_NAV_STANDALONE)
    add_subdirectory(driver)
endif()

add_subdirectory(navigation/nav_common/slam)
add_subdirectory(navigation/nav_common/perception)
add_subdirectory(navigation/perception/grid_esdf)
add_subdirectory(navigation/nav_common/planner)
add_subdirectory(navigation/nav_common/controller)
add_subdirectory(navigation)
add_subdirectory(auto_aim)
add_subdirectory(simulation)
add_subdirectory(app)

# 自主模式的决策回调由设备后端提供。
if(PURE_NAV_BUILD_TESTS)
    add_subdirectory(test)
    add_subdirectory(navigation/nav_common/test)
endif()
