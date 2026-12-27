find_package(Threads REQUIRED)
if(NOT TARGET pure_nav_shared_ring)
    add_subdirectory(../common/ring_buffer ${CMAKE_CURRENT_BINARY_DIR}/shared_ring)
endif()

add_library(pure_nav_driver_support INTERFACE)
target_include_directories(pure_nav_driver_support INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(pure_nav_driver_support INTERFACE pure_nav_core pure_nav_shared_ring pure_nav_log)

add_subdirectory(livox_driver)
add_subdirectory(hik_driver)
add_library(pure_nav_sentry_protocol STATIC
    serial_driver/src/sentry_protocol.cpp
    serial_driver/src/sentry_feedback.cpp)
target_include_directories(pure_nav_sentry_protocol PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/serial_driver/include
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(pure_nav_sentry_protocol PUBLIC pure_nav_core pure_nav_shared_ring pure_nav_log pure_nav_geometry)

add_library(pure_nav_serial_driver STATIC
    serial_driver/src/serial_driver.cpp
    serial_driver/src/config.cpp)
target_include_directories(pure_nav_serial_driver PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/serial_driver/include)
target_link_libraries(pure_nav_serial_driver PUBLIC pure_nav_driver_support pure_nav_sentry_protocol PRIVATE pure_nav_config)

add_library(pure_nav_driver INTERFACE)
target_link_libraries(pure_nav_driver INTERFACE pure_nav_livox_driver pure_nav_serial_driver pure_nav_hik_driver)

add_executable(bench_shared_ring ../test/test_driver/bench_shared_ring.cpp)
target_link_libraries(bench_shared_ring PRIVATE pure_nav_shared_ring)
pure_nav_set_executable_output_directory(bench_shared_ring tools)

if(PURE_NAV_BUILD_TESTS)
    add_executable(test_driver_configuration ../test/test_driver/test_driver_configuration.cpp)
    target_link_libraries(test_driver_configuration PRIVATE pure_nav_driver pure_nav_config)
    add_test(NAME driver_configuration COMMAND test_driver_configuration)
    add_executable(test_sentry_protocol ../test/test_driver/test_sentry_protocol.cpp)
    target_include_directories(test_sentry_protocol PRIVATE ../test/test_common)
    target_link_libraries(test_sentry_protocol PRIVATE pure_nav_serial_driver)
    add_test(NAME sentry_protocol COMMAND test_sentry_protocol)
    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    add_test(NAME sentry_vectors COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/../test/test_driver/sentry_vectors.py
        --check --binary $<TARGET_FILE:test_sentry_protocol>)
    add_executable(test_driver_contracts ../test/test_driver/test_driver_contracts.cpp)
    target_include_directories(test_driver_contracts PRIVATE ../test/test_common)
    target_link_libraries(test_driver_contracts PRIVATE pure_nav_driver util)
    add_test(NAME driver_contracts COMMAND test_driver_contracts $<TARGET_FILE:pure_nav_driver_process>)
    set_tests_properties(driver_contracts PROPERTIES TIMEOUT 20)

    # 冒烟测试：小规模跑一遍 seqlock 端到端收发并校验总数。
    add_test(NAME shared_ring_bench_smoke
             COMMAND bench_shared_ring run --impl seqlock --name /pure_nav_bench_smoke
                     --messages 100000 --bytes 2048 --capacity 256)
    add_test(NAME shared_ring_multi_writer COMMAND bench_shared_ring run --impl seqlock
             --name /pure_nav_bench_multi --messages 100003 --writers 4 --bytes 2048 --capacity 8)
    set_tests_properties(shared_ring_multi_writer shared_ring_bench_smoke PROPERTIES TIMEOUT 30)
endif()

target_compile_definitions(pure_nav_serial_driver PRIVATE
    PURE_NAV_SERIAL_CONFIG_DIR="${PROJECT_SOURCE_DIR}/config/driver")

# 手动硬件诊断工具默认生成，不依赖 PURE_NAV_BUILD_TESTS。
add_library(pure_nav_driver_monitor STATIC
    ../test/test_driver/ui/driver_monitor.cpp ../test/test_driver/ui/camera_monitor.cpp)
target_include_directories(pure_nav_driver_monitor PUBLIC ../test/test_driver/ui)
target_link_libraries(pure_nav_driver_monitor PUBLIC pure_nav_livox_driver pure_nav_hik_driver)
add_executable(test_driver_ui ../test/test_driver/ui/test_driver_ui.cpp)
target_link_libraries(test_driver_ui PRIVATE pure_nav_driver_monitor)
target_compile_definitions(test_driver_ui PRIVATE
    PURE_NAV_DRIVER_SELECTION="${PROJECT_SOURCE_DIR}/config/driver.yaml")
target_link_libraries(test_driver_ui PRIVATE pure_nav_config)
if(Pangolin_FOUND)
    target_compile_definitions(test_driver_ui PRIVATE PURE_NAV_DRIVER_UI_VISUAL=1)
    target_link_libraries(test_driver_ui PRIVATE ${Pangolin_LIBRARIES})
    target_include_directories(test_driver_ui PRIVATE ${Pangolin_INCLUDE_DIRS})
endif()
if(PURE_NAV_BUILD_TESTS)
    add_executable(test_hik_shared_memory ../test/test_driver/test_hik_shared_memory.cpp)
    target_link_libraries(test_hik_shared_memory PRIVATE pure_nav_driver_monitor)
    add_test(NAME hik_shared_memory COMMAND test_hik_shared_memory)
    if(PURE_NAV_MVS_INCLUDE AND PURE_NAV_MVS_LIBRARY)
        add_library(test_mock_mvs SHARED ../test/test_driver/mock_mvs.cpp)
        target_include_directories(test_mock_mvs PRIVATE hik_driver/src)
        target_include_directories(test_mock_mvs SYSTEM PRIVATE ${PURE_NAV_MVS_INCLUDE})
        target_link_libraries(test_mock_mvs PRIVATE Threads::Threads)
        find_package(Python3 REQUIRED COMPONENTS Interpreter)
        add_test(NAME hik_process COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/../test/test_driver/test_hik_process.py
            $<TARGET_FILE:pure_nav_driver_process> $<TARGET_FILE:test_driver_ui>
            $<TARGET_FILE:test_mock_mvs> ${PROJECT_SOURCE_DIR}/config/driver/hik.yaml)
        set_tests_properties(hik_process PROPERTIES TIMEOUT 30)
    endif()
    add_executable(test_driver_monitor ../test/test_driver/ui/test_driver_monitor.cpp)
    target_link_libraries(test_driver_monitor PRIVATE pure_nav_driver_monitor)
    add_test(NAME driver_monitor COMMAND test_driver_monitor $<TARGET_FILE:test_driver_ui>)
    set_tests_properties(driver_monitor PROPERTIES TIMEOUT 15)
endif()
