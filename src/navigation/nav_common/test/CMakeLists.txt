add_executable(test_nav_astar ../../planner/astar/test/test_astar.cpp)
target_link_libraries(test_nav_astar PRIVATE pure_nav_planner)
add_test(NAME nav_astar COMMAND test_nav_astar)

add_executable(test_motion_factories test_motion_factories.cpp)
target_link_libraries(test_motion_factories PRIVATE pure_nav_planner pure_nav_controller)
add_test(NAME motion_factories COMMAND test_motion_factories)
add_test(NAME motion_factories_astar COMMAND test_motion_factories astar)
add_test(NAME motion_factories_astar_bspline COMMAND test_motion_factories astar_bspline)

# Exercise the original kernels through their relocated build bridges when
# GTest is available. Factory contracts above do not require GTest.
find_package(GTest QUIET)
get_filename_component(PURE_NAV_ALGORITHM_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
if(TARGET GTest::gtest_main)
    if(TARGET pure_nav_planner)
        add_executable(test_nav_jps ${PURE_NAV_ALGORITHM_ROOT}/planner/jps/test/test_jps.cpp)
        target_link_libraries(test_nav_jps PRIVATE pure_nav_planner GTest::gtest_main)
        add_test(NAME nav_jps COMMAND test_nav_jps)
    endif()
    if(TARGET pure_nav_controller)
        add_executable(test_nav_pid
            ${PURE_NAV_ALGORITHM_ROOT}/controller/omni_pid/test/test_pid.cpp
            ${PURE_NAV_ALGORITHM_ROOT}/controller/omni_pid/test/test_types.cpp)
        target_link_libraries(test_nav_pid PRIVATE pure_nav_controller GTest::gtest_main)
        add_test(NAME nav_pid COMMAND test_nav_pid)
    endif()
    if(TARGET pure_nav_perception)
        add_executable(test_nav_terrain ${PURE_NAV_ALGORITHM_ROOT}/perception/terrain/test/test_algorithm.cpp)
        target_link_libraries(test_nav_terrain PRIVATE pure_nav_perception GTest::gtest_main)
        add_test(NAME nav_terrain COMMAND test_nav_terrain)
    endif()
    if(TARGET pure_nav_decision)
        add_executable(test_nav_decision
            ${PURE_NAV_ALGORITHM_ROOT}/decision/test/test_decision.cpp
            ${PURE_NAV_ALGORITHM_ROOT}/decision/test/test_environment_context.cpp)
        target_link_libraries(test_nav_decision PRIVATE pure_nav_decision GTest::gtest_main)
        add_test(NAME nav_decision COMMAND test_nav_decision)
    endif()
endif()

add_executable(test_grid_ego test_grid_ego.cpp)
target_link_libraries(test_grid_ego PRIVATE pure_nav_planner pure_nav_grid_esdf)
add_test(NAME grid_esdf_ego COMMAND test_grid_ego)
add_test(NAME grid_esdf_minco COMMAND test_grid_ego minco)
