add_library(pure_nav_planner STATIC
    jps/src/jps_algorithm.cpp jps/src/detail/jps_obstacle.cpp
    jps/src/detail/jps_neighbor.cpp jps/src/detail/jps_jump.cpp)
target_include_directories(pure_nav_planner PUBLIC jps/include)
find_package(yaml-cpp REQUIRED)
target_sources(pure_nav_planner PRIVATE common/factory.cpp)
target_include_directories(pure_nav_planner PUBLIC include PRIVATE ..)
target_link_libraries(pure_nav_planner PUBLIC pure_nav_core PRIVATE pure_nav_config pure_nav_bspline yaml-cpp)
target_compile_definitions(pure_nav_planner PRIVATE
    PURE_NAV_PLANNER_DEFAULT_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/../../../config/planner.yaml")
