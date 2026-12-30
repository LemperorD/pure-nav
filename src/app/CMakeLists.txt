find_package(yaml-cpp REQUIRED)
find_package(Threads REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_compile_definitions(PURE_NAV_RUN_DIR="${PROJECT_SOURCE_DIR}/run")
add_executable(pure_nav_ui_process ui.cpp)
target_link_libraries(pure_nav_ui_process PRIVATE pure_nav_config pure_nav_log yaml-cpp)
target_compile_definitions(pure_nav_ui_process PRIVATE
    PURE_NAV_UI_CONFIG="${PROJECT_SOURCE_DIR}/config/ui.yaml"
    PURE_NAV_UI_SERVER="${PROJECT_SOURCE_DIR}/src/ui/web/server.py"
    PURE_NAV_PYTHON="${Python3_EXECUTABLE}")
if(TARGET pure_nav_ui_visual)
    target_link_libraries(pure_nav_ui_process PRIVATE pure_nav_ui_visual)
    target_compile_definitions(pure_nav_ui_process PRIVATE PURE_NAV_UI_VISUAL=1)
endif()
add_subdirectory(app_common)
if(NOT TARGET pure_nav_runtime)
    add_subdirectory(../navigation/nav_common/runtime navigation_runtime)
endif()
add_executable(pure_nav pure_nav.cpp app_common/process_supervisor.cpp)
target_link_libraries(pure_nav PRIVATE pure_nav_app_common pure_nav_config pure_nav_log Threads::Threads)
target_compile_features(pure_nav PRIVATE cxx_std_17)
target_compile_definitions(pure_nav PRIVATE
    PURE_NAV_PROCESS_CONFIG="${PROJECT_SOURCE_DIR}/config/pure_nav.yaml")
if(TARGET pure_nav_slam)
    add_executable(pure_nav_navigation_process navigation.cpp)
    target_link_libraries(pure_nav_navigation_process PRIVATE pure_nav_log pure_nav_app_common pure_nav_runtime pure_nav_ui_snapshot pure_nav_slam pure_nav_planner pure_nav_controller ${CMAKE_DL_LIBS})
    target_compile_definitions(pure_nav_navigation_process PRIVATE
        PURE_NAV_NAVIGATION_CONFIG="${PROJECT_SOURCE_DIR}/config/navigation.yaml")
endif()

if(TARGET pure_nav_perception)
    add_executable(pure_nav_dynamic_replay dynamic_replay.cpp)
    target_link_libraries(pure_nav_dynamic_replay PRIVATE pure_nav_perception pure_nav_config pure_nav_log Threads::Threads)
    target_compile_definitions(pure_nav_dynamic_replay PRIVATE
        PURE_NAV_DYNAMIC_TRACKER_CONFIG="${PROJECT_SOURCE_DIR}/config/perception/dynamic_tracker.yaml")
    pure_nav_set_executable_output_directory(pure_nav_dynamic_replay tools)
endif()

if(TARGET pure_nav_simulation)
    add_library(pure_nav_app_sim_config STATIC app_common/simulation_config.cpp)
    target_compile_features(pure_nav_app_sim_config PUBLIC cxx_std_17)
    target_link_libraries(pure_nav_app_sim_config PUBLIC pure_nav_simulation pure_nav_config yaml-cpp)
    if(PURE_NAV_HAS_GAZEBO_SIM)
        add_executable(pure_nav_sim_robot sim_robot.cpp)
        target_link_libraries(pure_nav_sim_robot PRIVATE pure_nav_app_sim_config pure_nav_log Threads::Threads)
        pure_nav_set_executable_output_directory(pure_nav_sim_robot tools)
    endif()
    add_executable(pure_nav_simulation_cli sim.cpp)
    target_link_libraries(pure_nav_simulation_cli PRIVATE pure_nav_app_sim_config pure_nav_log Threads::Threads)
    pure_nav_set_executable_output_directory(pure_nav_simulation_cli tools)
    if(PURE_NAV_BUILD_TESTS)
        find_package(Python3 REQUIRED COMPONENTS Interpreter)
        add_test(NAME app_simulation COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/../simulation/test/test_cli.py
            $<TARGET_FILE:pure_nav_simulation_cli> "${PROJECT_SOURCE_DIR}/config/simulation/classic.yaml")
        set_tests_properties(app_simulation PROPERTIES TIMEOUT 30)
    endif()
endif()

if(TARGET pure_nav_simulation AND TARGET pure_nav_controller AND TARGET pure_nav_planner
   AND (PURE_NAV_HAS_GAZEBO_SIM OR PURE_NAV_HAS_GAZEBO_CLASSIC OR PURE_NAV_HAS_MUJOCO))
    add_executable(pure_nav_sim_navigation sim_navigation.cpp app_common/sim_navigation_options.cpp)
    target_include_directories(pure_nav_sim_navigation PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    target_link_libraries(pure_nav_sim_navigation PRIVATE pure_nav_log pure_nav_app_sim_config pure_nav_controller
        pure_nav_planner pure_nav_runtime pure_nav_ui_snapshot Threads::Threads)
    if(TARGET pure_nav_slam)
        target_link_libraries(pure_nav_sim_navigation PRIVATE pure_nav_slam)
        target_compile_definitions(pure_nav_sim_navigation PRIVATE PURE_NAV_SIM_LIO=1)
    endif()
    target_compile_definitions(pure_nav_sim_navigation PRIVATE
        PURE_NAV_SIM_NAVIGATION_CONFIG="${PROJECT_SOURCE_DIR}/config/simulation.yaml"
        PURE_NAV_SIM_SNAPSHOT="${PROJECT_SOURCE_DIR}/run/navigation.json"
        PURE_NAV_DYNAMIC_TRACKER_CONFIG="${PROJECT_SOURCE_DIR}/config/perception/dynamic_tracker.yaml")
    if(TARGET pure_nav_sim_autoaim)
        target_link_libraries(pure_nav_sim_navigation PRIVATE pure_nav_sim_autoaim)
        target_compile_definitions(pure_nav_sim_navigation PRIVATE PURE_NAV_SIM_AUTOAIM=1)
    endif()
    if(PURE_NAV_BUILD_TESTS)
        add_test(NAME sim_navigation_config COMMAND pure_nav_sim_navigation --check-config)
        if(PURE_NAV_HAS_GAZEBO_SIM)
            add_test(NAME gazebosim_navigation_arrival COMMAND pure_nav_sim_navigation
                --config "${PROJECT_SOURCE_DIR}/config/simulation.yaml"
                --goal -3.8 3.5 --duration 10 --fast --require-arrival
                --snapshot "${CMAKE_CURRENT_BINARY_DIR}/test_gazebosim_navigation.json")
            set_tests_properties(gazebosim_navigation_arrival PROPERTIES TIMEOUT 120 RUN_SERIAL TRUE)
            add_test(NAME gazebosim_navigation_arrival_pct COMMAND pure_nav_sim_navigation
                --config "${PROJECT_SOURCE_DIR}/config/simulation.yaml"
                --planner pct --goal -3.8 3.5 --duration 10 --fast --require-arrival
                --snapshot "${CMAKE_CURRENT_BINARY_DIR}/test_gazebosim_navigation_pct.json")
            set_tests_properties(gazebosim_navigation_arrival_pct PROPERTIES TIMEOUT 120 RUN_SERIAL TRUE)
            add_test(NAME gazebosim_navigation_minco_opt COMMAND pure_nav_sim_navigation
                --config "${PROJECT_SOURCE_DIR}/config/simulation.yaml"
                --planner grid_esdf_minco_opt --goal -3.8 3.5 --duration 12 --fast
                --require-arrival
                --snapshot "${CMAKE_CURRENT_BINARY_DIR}/test_gazebosim_navigation_minco_opt.json")
            set_tests_properties(gazebosim_navigation_minco_opt PROPERTIES TIMEOUT 120 RUN_SERIAL TRUE)
            add_test(NAME gazebosim_navigation_recovery COMMAND ${Python3_EXECUTABLE}
                "${PROJECT_SOURCE_DIR}/src/simulation/test/test_navigation_recovery.py"
                $<TARGET_FILE:pure_nav_sim_navigation>)
            set_tests_properties(gazebosim_navigation_recovery PROPERTIES TIMEOUT 70 RUN_SERIAL TRUE
                ENVIRONMENT "GZ_PARTITION=pure_nav_navigation_recovery_test")
            add_test(NAME gazebosim_navigation_recording COMMAND ${Python3_EXECUTABLE}
                "${PROJECT_SOURCE_DIR}/src/simulation/test/test_navigation_recording.py"
                $<TARGET_FILE:pure_nav_sim_navigation>
                "${PROJECT_SOURCE_DIR}/config/simulation.yaml")
            set_tests_properties(gazebosim_navigation_recording PROPERTIES TIMEOUT 120 RUN_SERIAL TRUE
                ENVIRONMENT "GZ_PARTITION=pure_nav_navigation_recording_test")
            add_test(NAME gazebosim_navigation_config COMMAND pure_nav_sim_navigation
                --config "${PROJECT_SOURCE_DIR}/config/simulation.yaml" --check-config)
            add_test(NAME gazebosim_web_navigation COMMAND ${Python3_EXECUTABLE}
                "${PROJECT_SOURCE_DIR}/src/simulation/test/test_navigation.py"
                $<TARGET_FILE:pure_nav_sim_navigation> "${PROJECT_SOURCE_DIR}/config/simulation.yaml")
            set_tests_properties(gazebosim_web_navigation PROPERTIES TIMEOUT 40 RUN_SERIAL TRUE)
            if(TARGET pure_nav_sim_autoaim)
                add_test(NAME gazebosim_arena_rotors COMMAND ${Python3_EXECUTABLE}
                    "${PROJECT_SOURCE_DIR}/src/simulation/test/test_arena_rotors.py"
                    $<TARGET_FILE:pure_nav_sim_navigation>)
                set_tests_properties(gazebosim_arena_rotors PROPERTIES TIMEOUT 200 RUN_SERIAL TRUE
                    ENVIRONMENT "GZ_PARTITION=pure_nav_arena_rotors_test")
                add_test(NAME gazebosim_web_navigation_autoaim COMMAND ${Python3_EXECUTABLE}
                    "${PROJECT_SOURCE_DIR}/src/simulation/test/test_navigation.py"
                    $<TARGET_FILE:pure_nav_sim_navigation> "${PROJECT_SOURCE_DIR}/config/simulation.yaml" --autoaim)
                set_tests_properties(gazebosim_web_navigation_autoaim PROPERTIES TIMEOUT 40 RUN_SERIAL TRUE)
                # 统一脚本使用正式 bin/；自定义输出目录只测试二进制链路。
                if(PURE_NAV_BIN_DIR STREQUAL "${PROJECT_SOURCE_DIR}/bin")
                    add_test(NAME gazebosim_joint_workbench COMMAND ${Python3_EXECUTABLE}
                        "${PROJECT_SOURCE_DIR}/src/simulation/test/test_joint_workbench.py" "${PROJECT_SOURCE_DIR}")
                    add_test(NAME gazebosim_navigation_workbench COMMAND ${Python3_EXECUTABLE}
                        "${PROJECT_SOURCE_DIR}/src/simulation/test/test_joint_workbench.py" "${PROJECT_SOURCE_DIR}" --no-autoaim)
                    set_tests_properties(gazebosim_joint_workbench gazebosim_navigation_workbench
                        PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)
                endif()
            endif()
        endif()
        if(PURE_NAV_HAS_GAZEBO_CLASSIC)
            add_test(NAME sim_navigation_arrival COMMAND pure_nav_sim_navigation --config "${PROJECT_SOURCE_DIR}/config/simulation/classic.yaml" --goal 1 0 --duration 22 --fast --require-arrival
                --snapshot "${CMAKE_CURRENT_BINARY_DIR}/test_sim_navigation.json")
            add_test(NAME sim_web_navigation COMMAND ${Python3_EXECUTABLE}
                "${PROJECT_SOURCE_DIR}/src/simulation/test/test_navigation.py" $<TARGET_FILE:pure_nav_sim_navigation>)
            set_tests_properties(sim_web_navigation PROPERTIES TIMEOUT 30
                ENVIRONMENT "GAZEBO_MASTER_URI=http://127.0.0.1:11369;GAZEBO_MODEL_DATABASE_URI=" RUN_SERIAL TRUE)
            set_tests_properties(sim_navigation_arrival PROPERTIES TIMEOUT 120
                ENVIRONMENT "GAZEBO_MASTER_URI=http://127.0.0.1:11367;GAZEBO_MODEL_DATABASE_URI=" RUN_SERIAL TRUE)
        endif()
        if(PURE_NAV_HAS_MUJOCO)
            add_test(NAME mujoco_navigation_config COMMAND pure_nav_sim_navigation
                --config "${PROJECT_SOURCE_DIR}/config/simulation/mujoco.yaml" --check-config)
            add_test(NAME mujoco_navigation_arrival COMMAND pure_nav_sim_navigation
                --config "${PROJECT_SOURCE_DIR}/config/simulation/mujoco.yaml"
                --goal -3.8 3.5 --duration 10 --fast --require-arrival
                --snapshot "${CMAKE_CURRENT_BINARY_DIR}/test_mujoco_navigation.json")
            set_tests_properties(mujoco_navigation_arrival PROPERTIES TIMEOUT 120 RUN_SERIAL TRUE)
            add_test(NAME mujoco_step_chassis_detour COMMAND pure_nav_sim_navigation
                --config "${PROJECT_SOURCE_DIR}/assets/simulation/mujoco/step_chassis/navigation.yaml"
                --goal 0.6 -2.3 --duration 25 --fast --require-arrival
                --snapshot "${CMAKE_CURRENT_BINARY_DIR}/test_step_chassis.json")
            set_tests_properties(mujoco_step_chassis_detour PROPERTIES TIMEOUT 120 RUN_SERIAL TRUE)
            add_test(NAME mujoco_step_chassis_detour_pct COMMAND pure_nav_sim_navigation
                --config "${PROJECT_SOURCE_DIR}/assets/simulation/mujoco/step_chassis/navigation.yaml"
                --planner pct --goal 0.6 -2.3 --duration 25 --fast --require-arrival
                --snapshot "${CMAKE_CURRENT_BINARY_DIR}/test_step_chassis_pct.json")
            set_tests_properties(mujoco_step_chassis_detour_pct PROPERTIES TIMEOUT 120 RUN_SERIAL TRUE)
        endif()
    endif()
endif()

if(TARGET pure_nav_driver)
    add_executable(pure_nav_driver_process driver.cpp)
    target_link_libraries(pure_nav_driver_process PRIVATE pure_nav_driver pure_nav_config pure_nav_log)
    target_include_directories(pure_nav_driver_process PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    target_compile_definitions(pure_nav_driver_process PRIVATE
        PURE_NAV_DRIVER_CONFIG="${PROJECT_SOURCE_DIR}/config/driver.yaml")
endif()

if(TARGET pure_nav_auto_aim)
    add_executable(pure_nav_auto_aim_process auto_aim.cpp)
    target_link_libraries(pure_nav_auto_aim_process PRIVATE
        pure_nav_auto_aim pure_nav_config pure_nav_log pure_nav_ui_snapshot)
    target_compile_definitions(pure_nav_auto_aim_process PRIVATE
        PURE_NAV_AUTOAIM_CONFIG="${PROJECT_SOURCE_DIR}/config/autoaim.yaml")
    if(PURE_NAV_BUILD_TESTS)
        add_test(NAME app_autoaim_config COMMAND pure_nav_auto_aim_process --check-config)
    endif()
endif()

# 参数网页复用真实模块加载器；默认完整构建产出，无需启用测试。
if(TARGET pure_nav_slam AND TARGET pure_nav_driver)
    add_executable(pure_nav_config_check ../ui/config_check.cpp app_common/process_supervisor.cpp)
    target_link_libraries(pure_nav_config_check PRIVATE pure_nav_app_common pure_nav_driver
        pure_nav_runtime pure_nav_slam pure_nav_planner pure_nav_controller
        pure_nav_auto_aim pure_nav_log)
    if(TARGET pure_nav_simulation)
        target_link_libraries(pure_nav_config_check PRIVATE pure_nav_simulation)
        target_compile_definitions(pure_nav_config_check PRIVATE PURE_NAV_CONFIG_SIMULATION=1)
    endif()
    if(TARGET pure_nav_sim_autoaim)
        target_link_libraries(pure_nav_config_check PRIVATE pure_nav_sim_autoaim)
        target_compile_definitions(pure_nav_config_check PRIVATE PURE_NAV_CONFIG_SIM_AUTOAIM=1)
    endif()
    if(PURE_NAV_BUILD_TESTS)
        add_test(NAME ui_parameters COMMAND ${Python3_EXECUTABLE}
            ${PROJECT_SOURCE_DIR}/src/ui/test/test_parameters.py $<TARGET_FILE:pure_nav_config_check>)
        set_tests_properties(ui_parameters PROPERTIES TIMEOUT 60)
        add_test(NAME app_autoaim_config_validation COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/app_common/test/test_autoaim_config.py
            $<TARGET_FILE:pure_nav_auto_aim_process> $<TARGET_FILE:pure_nav_config_check>)
        set_tests_properties(app_autoaim_config_validation PROPERTIES TIMEOUT 30)
    endif()
endif()

if(PURE_NAV_BUILD_TESTS)
    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    add_test(NAME ui_autoaim_web COMMAND ${Python3_EXECUTABLE}
        ${PROJECT_SOURCE_DIR}/src/ui/test/test_autoaim_web.py $<TARGET_FILE:pure_nav_ui_process>)
    set_tests_properties(ui_autoaim_web PROPERTIES TIMEOUT 20)
    add_test(NAME app_supervisor COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/app_common/test/test_supervisor.py $<TARGET_FILE:pure_nav>)
    set_tests_properties(app_supervisor PROPERTIES TIMEOUT 20)
    if(TARGET pure_nav_driver_process)
        add_test(NAME app_driver_config COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/app_common/test/test_driver_config.py $<TARGET_FILE:pure_nav_driver_process>)
        set_tests_properties(app_driver_config PROPERTIES TIMEOUT 20)
    endif()
    if(TARGET pure_nav_navigation_process)
        add_executable(test_livox_input ../navigation/nav_common/test/runtime/test_livox_input.cpp)
        target_link_libraries(test_livox_input PRIVATE pure_nav_runtime)
        add_test(NAME app_livox_input COMMAND test_livox_input $<TARGET_FILE:pure_nav_navigation_process>)
        set_tests_properties(app_livox_input PROPERTIES TIMEOUT 20)
        add_test(NAME app_slam_replay COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/../navigation/nav_common/test/runtime/test_replay.py
            $<TARGET_FILE:pure_nav_navigation_process>)
        set_tests_properties(app_slam_replay PROPERTIES TIMEOUT 30)
    endif()
endif()
if(PURE_NAV_BUILD_TESTS AND PURE_NAV_HAS_GAZEBO_SIM AND TARGET pure_nav_sim_navigation)
    add_test(NAME guganav_asset_scenarios COMMAND ${Python3_EXECUTABLE}
        "${PROJECT_SOURCE_DIR}/src/simulation/test/test_guganav_scenarios.py"
        $<TARGET_FILE:pure_nav_sim_navigation>)
    set_tests_properties(guganav_asset_scenarios PROPERTIES TIMEOUT 180 RUN_SERIAL TRUE)
endif()

if(PURE_NAV_HAS_MUJOCO AND TARGET pure_nav_planner AND TARGET pure_nav_slam)
    add_subdirectory(../simulation/sentry sentry)
endif()

if(PURE_NAV_BUILD_TESTS
   AND TARGET pure_nav_driver_process
   AND TARGET pure_nav_navigation_process
   AND TARGET pure_nav_auto_aim_process
   AND TARGET pure_nav_sim_navigation)
    add_test(NAME app_default_configs COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/app_common/test/test_default_configs.py
        $<TARGET_FILE:pure_nav>
        $<TARGET_FILE:pure_nav_driver_process>
        $<TARGET_FILE:pure_nav_navigation_process>
        $<TARGET_FILE:pure_nav_auto_aim_process>
        $<TARGET_FILE:pure_nav_ui_process>
        $<TARGET_FILE:pure_nav_sim_navigation>)
    set_tests_properties(app_default_configs PROPERTIES TIMEOUT 120)
endif()
