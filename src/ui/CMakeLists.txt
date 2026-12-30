find_package(yaml-cpp REQUIRED)
find_package(JPEG REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
execute_process(COMMAND ${Python3_EXECUTABLE} -c "import yaml"
    RESULT_VARIABLE _yaml_result ERROR_QUIET)
if(NOT _yaml_result EQUAL 0)
    message(FATAL_ERROR "参数表单需要 PyYAML：请运行 python3 -m pip install -r ${CMAKE_CURRENT_SOURCE_DIR}/web/requirements.txt")
endif()
unset(_yaml_result)
add_library(pure_nav_ui_snapshot STATIC debug_snapshot.cpp autoaim_snapshot.cpp debug_image.cpp)
target_include_directories(pure_nav_ui_snapshot PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(pure_nav_ui_snapshot PUBLIC pure_nav_core PRIVATE JPEG::JPEG)

option(PURE_NAV_UI_VISUAL "构建本地 RViz 风格调试视图（优先 Qt5 OpenGL，回退 Pangolin）" ON)
if(PURE_NAV_UI_VISUAL)
    find_package(Qt5 QUIET COMPONENTS Widgets OpenGL)
    find_package(OpenGL QUIET)
    if(Qt5Widgets_FOUND AND Qt5OpenGL_FOUND AND OpenGL_FOUND)
        add_library(pure_nav_ui_visual STATIC
            visual/gl_viewport.cpp
            visual/gl_viewport.hpp
            visual/qt_viewer.cpp
            visual/qt_viewer.hpp)
        set_target_properties(pure_nav_ui_visual PROPERTIES AUTOMOC ON)
        target_include_directories(pure_nav_ui_visual PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
        target_link_libraries(pure_nav_ui_visual PUBLIC
            pure_nav_core yaml-cpp Qt5::Widgets Qt5::OpenGL OpenGL::GL)

        add_executable(pure_nav_rviz visual/rviz_main.cpp)
        target_link_libraries(pure_nav_rviz PRIVATE pure_nav_ui_visual pure_nav_config)
        target_compile_definitions(pure_nav_rviz PRIVATE
            PURE_NAV_UI_CONFIG="${PROJECT_SOURCE_DIR}/config/ui.yaml")
        message(STATUS "pure_nav_ui_visual: 使用 Qt5 + OpenGL 本地 RViz 调试视图 (bin/pure_nav_rviz)")
    else()
        find_package(Pangolin QUIET CONFIG HINTS
            "${PROJECT_SOURCE_DIR}/build/thirdparty/install/lib/cmake/Pangolin")
        if(Pangolin_FOUND)
            add_library(pure_nav_ui_visual STATIC visual/viewer.cpp)
            target_include_directories(pure_nav_ui_visual PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
            target_link_libraries(pure_nav_ui_visual PUBLIC pure_nav_core yaml-cpp ${Pangolin_LIBRARIES})
            target_include_directories(pure_nav_ui_visual PRIVATE ${Pangolin_INCLUDE_DIRS})

            add_executable(pure_nav_rviz visual/rviz_main.cpp)
            target_link_libraries(pure_nav_rviz PRIVATE pure_nav_ui_visual pure_nav_config)
            target_compile_definitions(pure_nav_rviz PRIVATE
                PURE_NAV_UI_CONFIG="${PROJECT_SOURCE_DIR}/config/ui.yaml")
            message(STATUS "pure_nav_ui_visual: 使用 Pangolin 本地 3D 调试视图 (bin/pure_nav_rviz)")
        else()
            message(STATUS "pure_nav_ui_visual: 未找到 Qt5 或 Pangolin，跳过本地桌面调试视图")
        endif()
    endif()
endif()

option(PURE_NAV_UI_ROS2_BRIDGE "在检测到 ROS 2 时构建独立 RViz2 显示转发桥 (bin/pure_nav_ros2_bridge)" ON)

if(PURE_NAV_BUILD_TESTS)
    add_executable(test_ui_debug_image test/test_debug_image.cpp)
    target_link_libraries(test_ui_debug_image PRIVATE pure_nav_ui_snapshot JPEG::JPEG)
    add_test(NAME ui_debug_image COMMAND test_ui_debug_image)
    add_executable(test_ui_snapshot test/test_snapshot.cpp)
    target_link_libraries(test_ui_snapshot PRIVATE pure_nav_ui_snapshot yaml-cpp)
    add_test(NAME ui_snapshot COMMAND test_ui_snapshot)
    add_test(NAME ui_web COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/test/test_web.py)
    set_tests_properties(ui_web PROPERTIES TIMEOUT 20)
    find_program(PURE_NAV_NODE_EXECUTABLE node)
    if(PURE_NAV_NODE_EXECUTABLE)
        add_test(NAME ui_web_client COMMAND ${PURE_NAV_NODE_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/test/test_web_client.cjs)
    endif()
endif()
