find_package(yaml-cpp REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
execute_process(COMMAND ${Python3_EXECUTABLE} -c "import yaml"
    RESULT_VARIABLE _yaml_result ERROR_QUIET)
if(NOT _yaml_result EQUAL 0)
    message(FATAL_ERROR "参数表单需要 PyYAML：请运行 python3 -m pip install -r ${CMAKE_CURRENT_SOURCE_DIR}/web/requirements.txt")
endif()
unset(_yaml_result)
add_library(pure_nav_ui_snapshot STATIC debug_snapshot.cpp autoaim_snapshot.cpp)
target_include_directories(pure_nav_ui_snapshot PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(pure_nav_ui_snapshot PUBLIC pure_nav_core)

option(PURE_NAV_UI_VISUAL "构建 Pangolin 本地调试视图" OFF)
if(PURE_NAV_UI_VISUAL)
    find_package(Pangolin REQUIRED CONFIG HINTS
        "${PROJECT_SOURCE_DIR}/build/thirdparty/install/lib/cmake/Pangolin")
    add_library(pure_nav_ui_visual STATIC visual/viewer.cpp)
    target_include_directories(pure_nav_ui_visual PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
    target_link_libraries(pure_nav_ui_visual PUBLIC pure_nav_core yaml-cpp ${Pangolin_LIBRARIES})
    target_include_directories(pure_nav_ui_visual PRIVATE ${Pangolin_INCLUDE_DIRS})
endif()

if(PURE_NAV_BUILD_TESTS)
    add_executable(test_ui_snapshot test/test_snapshot.cpp)
    target_link_libraries(test_ui_snapshot PRIVATE pure_nav_ui_snapshot yaml-cpp)
    add_test(NAME ui_snapshot COMMAND test_ui_snapshot)
    add_test(NAME ui_web COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/test/test_web.py)
    add_test(NAME ui_autoaim_web COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/test/test_autoaim_web.py $<TARGET_FILE:pure_nav_ui_process>)
    set_tests_properties(ui_web ui_autoaim_web PROPERTIES TIMEOUT 20)
    find_program(PURE_NAV_NODE_EXECUTABLE node)
    if(PURE_NAV_NODE_EXECUTABLE)
        add_test(NAME ui_web_client COMMAND ${PURE_NAV_NODE_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/test/test_web_client.cjs)
    endif()
endif()
