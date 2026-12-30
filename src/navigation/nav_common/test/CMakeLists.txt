add_executable(test_nav_astar planner/astar/test_astar.cpp)
target_link_libraries(test_nav_astar PRIVATE pure_nav_planner)
add_test(NAME nav_astar COMMAND test_nav_astar)

add_executable(test_motion_factories test_motion_factories.cpp)
target_link_libraries(test_motion_factories PRIVATE pure_nav_planner pure_nav_controller)
add_test(NAME motion_factories COMMAND test_motion_factories)
add_test(NAME nav_pct COMMAND test_motion_factories pct)
add_test(NAME motion_factories_astar COMMAND test_motion_factories astar)
add_test(NAME motion_factories_astar_bspline COMMAND test_motion_factories astar_bspline)

add_executable(test_mpc controller/test_mpc.cpp)
target_link_libraries(test_mpc PRIVATE pure_nav_controller)
add_test(NAME mpc_tracking COMMAND test_mpc)

# GTest is optional for the algorithm unit tests.

find_package(GTest QUIET)
if(TARGET GTest::gtest_main)
    if(TARGET pure_nav_planner)
        add_executable(test_nav_jps planner/jps/test_jps.cpp)
        target_link_libraries(test_nav_jps PRIVATE pure_nav_planner GTest::gtest_main)
        add_test(NAME nav_jps COMMAND test_nav_jps)
    endif()
    if(TARGET pure_nav_controller)
        add_executable(test_nav_pid
            controller/pid/test_pid.cpp
            controller/pid/test_types.cpp)
        target_link_libraries(test_nav_pid PRIVATE pure_nav_controller GTest::gtest_main)
        add_test(NAME nav_pid COMMAND test_nav_pid)
    endif()
    if(TARGET pure_nav_perception)
        add_executable(test_nav_terrain perception/terrain/test_algorithm.cpp)
        target_link_libraries(test_nav_terrain PRIVATE pure_nav_perception GTest::gtest_main)
        add_test(NAME nav_terrain COMMAND test_nav_terrain)
    endif()

endif()

add_executable(test_grid_ego test_grid_ego.cpp)
target_link_libraries(test_grid_ego PRIVATE pure_nav_planner pure_nav_grid_esdf pure_nav_controller)
add_test(NAME grid_esdf_ego COMMAND test_grid_ego)
add_test(NAME grid_esdf_minco COMMAND test_grid_ego minco)
add_test(NAME grid_esdf_minco_opt COMMAND test_grid_ego minco_opt)
add_test(NAME grid_esdf_mppi COMMAND test_grid_ego mppi)

add_executable(test_grid_local_guard test_grid_local_guard.cpp)
target_link_libraries(test_grid_local_guard PRIVATE pure_nav_planner pure_nav_grid_esdf pure_nav_controller)
add_test(NAME grid_local_guard_obstacle COMMAND test_grid_local_guard obstacle)
add_test(NAME grid_local_guard_slope COMMAND test_grid_local_guard slope)
add_test(NAME grid_local_guard_terrain COMMAND test_grid_local_guard terrain)
if(EXISTS "${PROJECT_SOURCE_DIR}/.cache/neupan/venv/bin/python")
    add_test(NAME grid_esdf_neupan COMMAND test_grid_ego neupan)
endif()
