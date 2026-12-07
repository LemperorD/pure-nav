get_filename_component(PURE_NAV_NAV_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
get_filename_component(PURE_NAV_NAV_COMMON_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE)
set(PURE_NAV_JPS_ROOT "${PURE_NAV_NAV_ROOT}/planner/jps")
set(PURE_NAV_ASTAR_ROOT "${PURE_NAV_NAV_ROOT}/planner/astar")
add_library(pure_nav_planner STATIC
    ${PURE_NAV_ASTAR_ROOT}/src/astar_algorithm.cpp
    ${PURE_NAV_JPS_ROOT}/src/jps_algorithm.cpp
    ${PURE_NAV_JPS_ROOT}/src/detail/jps_obstacle.cpp
    ${PURE_NAV_JPS_ROOT}/src/detail/jps_neighbor.cpp
    ${PURE_NAV_JPS_ROOT}/src/detail/jps_jump.cpp factory.cpp grid_ego.cpp)
target_include_directories(pure_nav_planner PUBLIC
    ${PURE_NAV_ASTAR_ROOT}/include ${PURE_NAV_JPS_ROOT}/include ${PURE_NAV_NAV_COMMON_ROOT}/.. ${PURE_NAV_NAV_COMMON_ROOT})
target_link_libraries(pure_nav_planner PUBLIC pure_nav_core PRIVATE pure_nav_config pure_nav_bspline)
target_compile_definitions(pure_nav_planner PRIVATE
    PURE_NAV_PLANNER_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/backends")
