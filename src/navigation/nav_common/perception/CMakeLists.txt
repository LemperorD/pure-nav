get_filename_component(PURE_NAV_PERCEPTION_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../perception" ABSOLUTE)
set(PURE_NAV_TERRAIN_ROOT "${PURE_NAV_PERCEPTION_ROOT}/terrain")
add_subdirectory("${PURE_NAV_PERCEPTION_ROOT}/ROG-Map" rog_map)
add_subdirectory("${PURE_NAV_PERCEPTION_ROOT}/M-detector" m_detector)

add_library(pure_nav_perception STATIC
    ${PURE_NAV_TERRAIN_ROOT}/src/persistent_voxel_map.cpp
    ${PURE_NAV_TERRAIN_ROOT}/src/per_frame_height_map.cpp
    ${PURE_NAV_TERRAIN_ROOT}/dynamic_tracker.cpp
    ${PURE_NAV_TERRAIN_ROOT}/dynamic_pipeline.cpp)
target_include_directories(pure_nav_perception PUBLIC
    ${PURE_NAV_TERRAIN_ROOT}/include ${CMAKE_CURRENT_SOURCE_DIR}/../..)
target_link_libraries(pure_nav_perception PUBLIC pure_nav_core pure_nav_rog_map pure_nav_m_detector PRIVATE pure_nav_config)

if(PURE_NAV_BUILD_TESTS)
    add_executable(test_rog_map ../test/perception/test_rog_map.cpp)
    target_link_libraries(test_rog_map PRIVATE pure_nav_perception pure_nav_config)
    target_compile_definitions(test_rog_map PRIVATE
        PURE_NAV_ROG_MAP_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/../../../../config/perception/rog_map.yaml")
    add_test(NAME rog_map COMMAND test_rog_map)

    add_executable(test_dynamic_tracker ../test/perception/test_dynamic_tracker.cpp)
    target_link_libraries(test_dynamic_tracker PRIVATE pure_nav_perception)
    add_test(NAME dynamic_tracker COMMAND test_dynamic_tracker)

    add_executable(test_dynamic_pipeline ../test/perception/test_dynamic_pipeline.cpp)
    target_link_libraries(test_dynamic_pipeline PRIVATE pure_nav_perception pure_nav_config)
    target_compile_definitions(test_dynamic_pipeline PRIVATE
        PURE_NAV_DYNAMIC_TRACKER_CONFIG="${PROJECT_SOURCE_DIR}/config/perception/dynamic_tracker.yaml")
    add_test(NAME dynamic_pipeline COMMAND test_dynamic_pipeline)

    add_executable(test_m_detector ../test/perception/test_m_detector.cpp)
    target_link_libraries(test_m_detector PRIVATE pure_nav_m_detector)
    add_test(NAME m_detector COMMAND test_m_detector)
endif()
