find_package(Threads REQUIRED)
if(NOT TARGET pure_nav_shared_ring)
    add_subdirectory(../common/ring_buffer ${CMAKE_CURRENT_BINARY_DIR}/shared_ring)
endif()

add_library(pure_nav_driver_support INTERFACE)
target_include_directories(pure_nav_driver_support INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(pure_nav_driver_support INTERFACE pure_nav_core pure_nav_shared_ring pure_nav_log)

add_subdirectory(livox_driver)
add_library(pure_nav_serial_driver STATIC serial_driver/src/serial_driver.cpp serial_driver/src/config.cpp)
target_include_directories(pure_nav_serial_driver PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/serial_driver/include)
target_link_libraries(pure_nav_serial_driver PUBLIC pure_nav_driver_support PRIVATE pure_nav_config)

add_library(pure_nav_driver INTERFACE)
target_link_libraries(pure_nav_driver INTERFACE pure_nav_livox_driver pure_nav_serial_driver)

if(PURE_NAV_BUILD_TESTS)
    add_executable(test_driver_configuration ../test/test_driver/test_driver_configuration.cpp)
    target_link_libraries(test_driver_configuration PRIVATE pure_nav_driver pure_nav_config)
    add_test(NAME driver_configuration COMMAND test_driver_configuration)
    add_executable(test_driver_contracts ../test/test_driver/test_driver_contracts.cpp)
    target_include_directories(test_driver_contracts PRIVATE ../test/test_common)
    target_link_libraries(test_driver_contracts PRIVATE pure_nav_driver util)
    add_test(NAME driver_contracts COMMAND test_driver_contracts $<TARGET_FILE:pure_nav_driver_process>)
    set_tests_properties(driver_contracts PROPERTIES TIMEOUT 20)
endif()

target_compile_definitions(pure_nav_serial_driver PRIVATE
    PURE_NAV_SERIAL_CONFIG_DIR="${PROJECT_SOURCE_DIR}/config/driver")

# 手动硬件诊断工具默认生成，不依赖 PURE_NAV_BUILD_TESTS。
add_library(pure_nav_driver_monitor STATIC
    ../test/test_driver/ui/driver_monitor.cpp)
target_include_directories(pure_nav_driver_monitor PUBLIC ../test/test_driver/ui)
target_link_libraries(pure_nav_driver_monitor PUBLIC pure_nav_livox_driver)
add_executable(test_driver_ui ../test/test_driver/ui/test_driver_ui.cpp)
target_link_libraries(test_driver_ui PRIVATE pure_nav_driver_monitor)
if(TARGET pure_nav_ui_visual)
    target_compile_definitions(test_driver_ui PRIVATE PURE_NAV_DRIVER_UI_VISUAL=1)
    target_link_libraries(test_driver_ui PRIVATE pure_nav_ui_visual)
endif()
if(PURE_NAV_BUILD_TESTS)
    add_executable(test_driver_monitor ../test/test_driver/ui/test_driver_monitor.cpp)
    target_link_libraries(test_driver_monitor PRIVATE pure_nav_driver_monitor)
    add_test(NAME driver_monitor COMMAND test_driver_monitor $<TARGET_FILE:test_driver_ui>)
    set_tests_properties(driver_monitor PROPERTIES TIMEOUT 15)
endif()
