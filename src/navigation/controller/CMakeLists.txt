add_library(pure_nav_controller STATIC
    omni_pid/src/core/pid.cpp
    src/pid_controller.cpp)
target_compile_features(pure_nav_controller PUBLIC cxx_std_17)
target_include_directories(pure_nav_controller PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/omni_pid/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/../include"
    "${CMAKE_CURRENT_SOURCE_DIR}/../..")

if(PURE_NAV_BUILD_TESTS)
    find_package(GTest REQUIRED)
    add_executable(test_pid_controller
        test/test_pid_controller.cpp
        omni_pid/test/test_pid.cpp
        omni_pid/test/test_types.cpp)
    target_link_libraries(test_pid_controller PRIVATE pure_nav_controller GTest::gtest_main)
    add_test(NAME pid_controller COMMAND test_pid_controller)
endif()
