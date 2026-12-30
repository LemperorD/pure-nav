get_filename_component(PURE_NAV_NAV_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
get_filename_component(PURE_NAV_NAV_COMMON_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE)
set(PURE_NAV_PLANNER_ALGORITHM_ROOT "${PURE_NAV_NAV_ROOT}/planner")
set(PURE_NAV_ASTAR_ROOT "${PURE_NAV_PLANNER_ALGORITHM_ROOT}/astar")
set(PURE_NAV_JPS_ROOT "${PURE_NAV_PLANNER_ALGORITHM_ROOT}/jps")
set(PURE_NAV_GRID_LOCAL_ROOT "${PURE_NAV_PLANNER_ALGORITHM_ROOT}/grid_local")
set(PURE_NAV_EGO_ROOT "${PURE_NAV_PLANNER_ALGORITHM_ROOT}/ego_planner")
set(PURE_NAV_MINCO_ROOT "${PURE_NAV_PLANNER_ALGORITHM_ROOT}/minco")
add_library(pure_nav_planner STATIC
    factory.cpp
    ${PURE_NAV_PLANNER_ALGORITHM_ROOT}/pct/pct.cpp
    ${PURE_NAV_PLANNER_ALGORITHM_ROOT}/neupan/src/solver.cpp
    ${PURE_NAV_PLANNER_ALGORITHM_ROOT}/mppi/src/mppi.cpp
    ${PURE_NAV_ASTAR_ROOT}/src/astar_algorithm.cpp
    ${PURE_NAV_JPS_ROOT}/src/jps_algorithm.cpp
    ${PURE_NAV_JPS_ROOT}/src/detail/jps_obstacle.cpp
    ${PURE_NAV_JPS_ROOT}/src/detail/jps_neighbor.cpp
    ${PURE_NAV_JPS_ROOT}/src/detail/jps_jump.cpp
    ${PURE_NAV_GRID_LOCAL_ROOT}/src/grid_local.cpp
    ${PURE_NAV_EGO_ROOT}/src/ego_planner.cpp
    ${PURE_NAV_MINCO_ROOT}/src/minco.cpp
    ${PURE_NAV_MINCO_ROOT}/src/minco_opt.cpp)
target_include_directories(pure_nav_planner PUBLIC
    ${PURE_NAV_ASTAR_ROOT}/include ${PURE_NAV_JPS_ROOT}/include
    ${PURE_NAV_MINCO_ROOT}/include
    ${PURE_NAV_NAV_COMMON_ROOT}/.. ${PURE_NAV_NAV_COMMON_ROOT}
    PRIVATE ${PURE_NAV_PLANNER_ALGORITHM_ROOT}/neupan/include
    ${PURE_NAV_PLANNER_ALGORITHM_ROOT}/mppi/include
    ${PURE_NAV_EGO_ROOT}/include ${PURE_NAV_GRID_LOCAL_ROOT}/include)
target_link_libraries(pure_nav_planner PUBLIC pure_nav_core
    PRIVATE pure_nav_config pure_nav_bspline pure_nav_grid_esdf)
target_include_directories(pure_nav_planner SYSTEM PRIVATE
    ${PURE_NAV_MINCO_ROOT}/thirdparty)
target_compile_definitions(pure_nav_planner PRIVATE
    PURE_NAV_NEUPAN_PYTHON="${PROJECT_SOURCE_DIR}/.cache/neupan/venv/bin/python"
    PURE_NAV_NEUPAN_WORKER="${PURE_NAV_PLANNER_ALGORITHM_ROOT}/neupan/worker.py"
    PURE_NAV_PLANNER_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/backends")
