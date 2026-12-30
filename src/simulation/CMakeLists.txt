include(cmake/backends.cmake)
# 目录按职责分层：backends 只放仿真引擎实现，bridge 放仿真与导航/自瞄的
# 适配层，common 放多个后端共享的数据构造。公共入口仍在根目录
# simulation.hpp，下游只通过 "simulation/..." 包含头文件。
if(NOT TARGET pure_nav_sentry_protocol)
    add_library(pure_nav_sentry_protocol STATIC
        ../driver/serial_driver/src/sentry_protocol.cpp
        ../driver/serial_driver/src/sentry_feedback.cpp)
    target_include_directories(pure_nav_sentry_protocol PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/../driver/serial_driver/include
        ${CMAKE_CURRENT_SOURCE_DIR}/../driver/include)
    target_link_libraries(pure_nav_sentry_protocol PUBLIC pure_nav_core pure_nav_shared_ring pure_nav_log pure_nav_geometry)
endif()

add_library(pure_nav_simulation STATIC
    factory.cpp
    backends/gazebo_classic/gazebo_classic.cpp
    backends/gazebo_sim/gazebo_sim.cpp
    backends/gazebo_sim/lidar_projection.cpp
    backends/gazebo_sim/robot_control.cpp
    backends/gazebo_sim/rotor_control.cpp
    backends/gazebo_sim/scenario_control.cpp
    backends/gazebo_sim/scene_ray.cpp
    backends/gazebo_sim/terrain_truth.cpp
    backends/ignition/ignition_gazebo.cpp
    backends/mujoco/mujoco.cpp
    bridge/motion_schedule.cpp
    bridge/navigation_frames.cpp
    bridge/sentry_chassis_bridge.cpp
    bridge/sim_mcu.cpp
    bridge/stuck_recovery.cpp
    common/mid360_scan_pattern.cpp)
target_include_directories(pure_nav_simulation PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/..)
target_link_libraries(pure_nav_simulation PUBLIC pure_nav_core pure_nav_sentry_protocol PRIVATE pure_nav_config)
target_compile_definitions(pure_nav_simulation PRIVATE
    PURE_NAV_SIMULATION_CONFIG="${PROJECT_SOURCE_DIR}/config/simulation.yaml")
if(PURE_NAV_HAS_GAZEBO_CLASSIC)
    find_package(gazebo 11 REQUIRED)
    find_package(TBB REQUIRED)
    target_compile_definitions(pure_nav_simulation PUBLIC PURE_NAV_HAS_GAZEBO_CLASSIC=1)
    target_include_directories(pure_nav_simulation SYSTEM PRIVATE ${GAZEBO_INCLUDE_DIRS})
    target_link_directories(pure_nav_simulation PUBLIC ${GAZEBO_LIBRARY_DIRS})
    target_link_libraries(pure_nav_simulation PRIVATE ${GAZEBO_LIBRARIES} TBB::tbb)
    separate_arguments(_gazebo_flags NATIVE_COMMAND "${GAZEBO_CXX_FLAGS}")
    target_compile_options(pure_nav_simulation PRIVATE ${_gazebo_flags})
endif()
if(PURE_NAV_BUILD_TESTS)
    add_executable(test_navigation_frames test/test_navigation_frames.cpp)
    target_include_directories(test_navigation_frames PRIVATE ../test/test_common)
    target_link_libraries(test_navigation_frames PRIVATE pure_nav_simulation)
    add_test(NAME simulation_navigation_frames COMMAND test_navigation_frames)
    add_executable(test_stuck_recovery test/test_stuck_recovery.cpp)
    target_include_directories(test_stuck_recovery PRIVATE ../test/test_common)
    target_link_libraries(test_stuck_recovery PRIVATE pure_nav_simulation)
    add_test(NAME simulation_stuck_recovery COMMAND test_stuck_recovery)
    add_executable(test_motion_schedule test/test_motion_schedule.cpp)
    target_include_directories(test_motion_schedule PRIVATE ../test/test_common)
    target_link_libraries(test_motion_schedule PRIVATE pure_nav_simulation)
    add_test(NAME simulation_motion_schedule COMMAND test_motion_schedule)
    add_executable(test_sentry_chassis_bridge test/test_sentry_chassis_bridge.cpp)
    target_include_directories(test_sentry_chassis_bridge PRIVATE ../test/test_common)
    target_link_libraries(test_sentry_chassis_bridge PRIVATE pure_nav_simulation)
    add_test(NAME simulation_sentry_chassis_bridge COMMAND test_sentry_chassis_bridge)
    add_executable(test_sim_mcu test/test_sim_mcu.cpp)
    target_include_directories(test_sim_mcu PRIVATE ../test/test_common)
    target_link_libraries(test_sim_mcu PRIVATE pure_nav_simulation)
    add_test(NAME simulation_sim_mcu COMMAND test_sim_mcu)
    add_executable(test_simulation test/test_simulation.cpp)
    target_include_directories(test_simulation PRIVATE ../test/test_common)
    target_link_libraries(test_simulation PRIVATE pure_nav_simulation)
    target_compile_definitions(test_simulation PRIVATE PURE_NAV_CLASSIC_CONFIG="${PROJECT_SOURCE_DIR}/config/simulation/classic.yaml")
    add_test(NAME simulation_contracts COMMAND test_simulation)
    set_tests_properties(simulation_contracts PROPERTIES TIMEOUT 30)
endif()

if(PURE_NAV_HAS_GAZEBO_SIM)
    find_package(gz-sim8 REQUIRED)
    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    add_custom_target(pure_nav_sim_resources ALL
        COMMAND ${Python3_EXECUTABLE} ${PROJECT_SOURCE_DIR}/scripts/simulation/prepareGuganavVisuals.py
        COMMENT "Preparing original visual meshes with unit normals")
    add_dependencies(pure_nav_simulation pure_nav_sim_resources)
    target_compile_definitions(pure_nav_simulation PUBLIC PURE_NAV_HAS_GAZEBO_SIM=1)
    target_compile_definitions(pure_nav_simulation PRIVATE
        PURE_NAV_GUGANAV_MODELS="${PROJECT_SOURCE_DIR}/assets/simulation/models"
        PURE_NAV_SIM_RESOURCES="${PROJECT_SOURCE_DIR}/assets/simulation/cache")
    find_package(gz-common5 REQUIRED COMPONENTS graphics)
    target_link_libraries(pure_nav_simulation PRIVATE gz-sim8::gz-sim8 gz-common5::gz-common5-graphics)
endif()
if(PURE_NAV_HAS_GAZEBO_SIM AND PURE_NAV_BUILD_TESTS)
    add_executable(test_lidar_projection test/test_lidar_projection.cpp)
    target_include_directories(test_lidar_projection PRIVATE ../test/test_common)
    target_compile_definitions(test_lidar_projection PRIVATE PURE_NAV_HAS_GAZEBO_SIM=1)
    target_link_libraries(test_lidar_projection PRIVATE pure_nav_simulation gz-sim8::gz-sim8)
    add_test(NAME simulation_lidar_projection COMMAND test_lidar_projection)
    add_executable(test_gazebo_sim test/test_gazebo_sim.cpp)
    target_include_directories(test_gazebo_sim PRIVATE ../test/test_common)
    target_link_libraries(test_gazebo_sim PRIVATE pure_nav_simulation)
    target_compile_definitions(test_gazebo_sim PRIVATE PURE_NAV_GZ_CONFIG="${PROJECT_SOURCE_DIR}/config/simulation.yaml")
    add_test(NAME gazebosim_contracts COMMAND test_gazebo_sim)
    set_tests_properties(gazebosim_contracts PROPERTIES TIMEOUT 60 RUN_SERIAL TRUE)
endif()
if(PURE_NAV_HAS_GAZEBO_SIM AND PURE_NAV_BUILD_TESTS)
    add_executable(test_scenario_control test/test_scenario_control.cpp)
    target_include_directories(test_scenario_control PRIVATE ../test/test_common)
    target_link_libraries(test_scenario_control PRIVATE pure_nav_simulation gz-sim8::gz-sim8)
    add_test(NAME simulation_scenario_control COMMAND test_scenario_control)
    set_tests_properties(simulation_scenario_control PROPERTIES TIMEOUT 60 RUN_SERIAL TRUE)
    add_executable(test_rotor_control test/test_rotor_control.cpp)
    target_include_directories(test_rotor_control PRIVATE ../test/test_common)
    target_link_libraries(test_rotor_control PRIVATE pure_nav_simulation gz-sim8::gz-sim8)
    add_test(NAME simulation_rotor_control COMMAND test_rotor_control)
    set_tests_properties(simulation_rotor_control PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)
    add_executable(test_scene_ray test/test_scene_ray.cpp)
    target_include_directories(test_scene_ray PRIVATE ../test/test_common)
    target_link_libraries(test_scene_ray PRIVATE pure_nav_simulation gz-sim8::gz-sim8)
    target_compile_definitions(test_scene_ray PRIVATE PURE_NAV_HAS_GAZEBO_SIM=1
        PURE_NAV_RAY_MESH="${PROJECT_SOURCE_DIR}/assets/simulation/fixtures/square.stl")
    add_test(NAME simulation_mesh_rays COMMAND test_scene_ray)
    add_executable(test_four_axis_simulation test/test_four_axis_simulation.cpp)
    target_include_directories(test_four_axis_simulation PRIVATE ../test/test_common)
    target_link_libraries(test_four_axis_simulation PRIVATE pure_nav_simulation gz-sim8::gz-sim8)
    target_compile_definitions(test_four_axis_simulation PRIVATE
        PURE_NAV_FOUR_AXIS_SDF="${PROJECT_SOURCE_DIR}/assets/simulation/fixtures/sentry_four_axis.sdf")
    add_test(NAME simulation_four_axis_feedback COMMAND test_four_axis_simulation)
    set_tests_properties(simulation_four_axis_feedback PROPERTIES TIMEOUT 60 RUN_SERIAL TRUE
        ENVIRONMENT "GZ_PARTITION=pure_nav_four_axis_test")
endif()
if(PURE_NAV_HAS_GAZEBO_SIM)
    # Manual rendering diagnostic is built by the normal project build.
    add_executable(test_gazebo_sensors test/test_gazebo_sensors.cpp)
    target_link_libraries(test_gazebo_sensors PRIVATE pure_nav_simulation gz-sim8::gz-sim8)
    option(PURE_NAV_TEST_RENDERING "运行需要 Ogre2/EGL 的传感器测试" OFF)
    if(PURE_NAV_BUILD_TESTS AND PURE_NAV_TEST_RENDERING)
        add_test(NAME gazebosim_rendering_sensors COMMAND test_gazebo_sensors)
        set_tests_properties(gazebosim_rendering_sensors PROPERTIES TIMEOUT 60 RUN_SERIAL TRUE)
    endif()
endif()
if(PURE_NAV_BUILD_TESTS)
    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    add_test(NAME simulation_visual_normals COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/test/test_guganav_visuals.py)
    add_test(NAME simulation_world_catalog COMMAND ${Python3_EXECUTABLE}
        ${PROJECT_SOURCE_DIR}/scripts/simulation/test_world_catalog.py)
    set_tests_properties(simulation_world_catalog PROPERTIES TIMEOUT 120 RUN_SERIAL TRUE)
    add_test(NAME simulation_lidar_mount_frames COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/test/test_lidar_mount_frames.py)
    set_tests_properties(simulation_lidar_mount_frames PROPERTIES TIMEOUT 60)
endif()

if(PURE_NAV_HAS_IGNITION_GAZEBO)
    find_package(ignition-gazebo6 REQUIRED)
    target_compile_definitions(pure_nav_simulation PUBLIC PURE_NAV_HAS_IGNITION_GAZEBO=1)
    target_link_libraries(pure_nav_simulation PRIVATE ignition-gazebo6::ignition-gazebo6)
endif()
if(PURE_NAV_BUILD_TESTS AND PURE_NAV_HAS_IGNITION_GAZEBO)
    add_executable(test_ignition_gazebo test/test_ignition_gazebo.cpp)
    target_include_directories(test_ignition_gazebo PRIVATE ../test/test_common)
    target_link_libraries(test_ignition_gazebo PRIVATE pure_nav_simulation)
    target_compile_definitions(test_ignition_gazebo PRIVATE
        PURE_NAV_IGNITION_CONFIG="${PROJECT_SOURCE_DIR}/config/simulation/ignition.yaml")
    add_test(NAME ignition_gazebo_contracts COMMAND test_ignition_gazebo)
    set_tests_properties(ignition_gazebo_contracts PROPERTIES TIMEOUT 60 RUN_SERIAL TRUE)
endif()

if(PURE_NAV_HAS_MUJOCO)
    find_package(mujoco REQUIRED)
    target_compile_definitions(pure_nav_simulation PUBLIC PURE_NAV_HAS_MUJOCO=1)
    target_link_libraries(pure_nav_simulation PRIVATE mujoco::mujoco)
endif()
if(PURE_NAV_BUILD_TESTS AND PURE_NAV_HAS_MUJOCO)
    add_executable(test_mujoco test/test_mujoco.cpp)
    target_include_directories(test_mujoco PRIVATE ../test/test_common)
    target_link_libraries(test_mujoco PRIVATE pure_nav_simulation)
    target_compile_definitions(test_mujoco PRIVATE
        PURE_NAV_MUJOCO_CONFIG="${PROJECT_SOURCE_DIR}/config/simulation/mujoco.yaml")
    add_test(NAME mujoco_contracts COMMAND test_mujoco)
    set_tests_properties(mujoco_contracts PROPERTIES TIMEOUT 60 RUN_SERIAL TRUE)
endif()

# 自瞄闭环适配在完整/standalone 构建中可用；基础仿真独立构建不依赖自瞄。
if(TARGET pure_nav_auto_aim)
    add_library(pure_nav_sim_autoaim STATIC bridge/autoaim_simulation.cpp
        bridge/vision_pipeline.cpp)
    target_include_directories(pure_nav_sim_autoaim PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/..)
    target_link_libraries(pure_nav_sim_autoaim PUBLIC pure_nav_simulation
        pure_nav_auto_aim pure_nav_ui_snapshot PRIVATE pure_nav_config
        pure_nav_perception)
    target_compile_definitions(pure_nav_sim_autoaim PRIVATE
        PURE_NAV_GUGANAV_MODELS="${PROJECT_SOURCE_DIR}/assets/simulation/models"
        PURE_NAV_SIM_RESOURCES="${PROJECT_SOURCE_DIR}/assets/simulation/cache")
endif()

if(TARGET pure_nav_sim_autoaim AND PURE_NAV_HAS_GAZEBO_SIM AND PURE_NAV_BUILD_TESTS)
    add_executable(test_autoaim_simulation test/test_autoaim_simulation.cpp)
    target_include_directories(test_autoaim_simulation PRIVATE ../test/test_common)
    target_link_libraries(test_autoaim_simulation PRIVATE pure_nav_sim_autoaim yaml-cpp)
    target_compile_definitions(test_autoaim_simulation PRIVATE
        PURE_NAV_SIM_AIM_CONFIG="${PROJECT_SOURCE_DIR}/config/simulation/autoaim.yaml"
        PURE_NAV_SIM_GZ_CONFIG="${PROJECT_SOURCE_DIR}/config/simulation.yaml")
    add_test(NAME gazebosim_autoaim_closed_loop COMMAND test_autoaim_simulation)
    set_tests_properties(gazebosim_autoaim_closed_loop PROPERTIES TIMEOUT 60 RUN_SERIAL TRUE
        ENVIRONMENT "GZ_PARTITION=pure_nav_autoaim_test")
    add_executable(test_autoaim_lidar_simulation test/test_autoaim_lidar_simulation.cpp)
    target_include_directories(test_autoaim_lidar_simulation PRIVATE ../test/test_common)
    target_link_libraries(test_autoaim_lidar_simulation PRIVATE pure_nav_sim_autoaim yaml-cpp)
    target_compile_definitions(test_autoaim_lidar_simulation PRIVATE
        PURE_NAV_SIM_AIM_CONFIG="${PROJECT_SOURCE_DIR}/config/simulation/autoaim_lidar.yaml"
        PURE_NAV_SIM_GZ_CONFIG="${PROJECT_SOURCE_DIR}/config/simulation.yaml")
    add_test(NAME gazebosim_autoaim_lidar_closed_loop COMMAND test_autoaim_lidar_simulation)
    set_tests_properties(gazebosim_autoaim_lidar_closed_loop PROPERTIES TIMEOUT 60 RUN_SERIAL TRUE
        ENVIRONMENT "GZ_PARTITION=pure_nav_autoaim_lidar_test")
endif()

if(TARGET pure_nav_sim_autoaim AND PURE_NAV_HAS_GAZEBO_SIM AND PURE_NAV_BUILD_TESTS AND PURE_NAV_TEST_RENDERING)
    add_test(NAME gazebosim_rendered_autoaim COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/test/test_rendered_autoaim.py $<TARGET_FILE:pure_nav_sim_navigation>)
    set_tests_properties(gazebosim_rendered_autoaim PROPERTIES TIMEOUT 90 RUN_SERIAL TRUE)
endif()
