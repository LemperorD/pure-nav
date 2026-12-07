get_filename_component(PURE_NAV_TERRAIN_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../perception/terrain" ABSOLUTE)
add_library(pure_nav_perception STATIC
    ${PURE_NAV_TERRAIN_ROOT}/src/persistent_voxel_map.cpp
    ${PURE_NAV_TERRAIN_ROOT}/src/per_frame_height_map.cpp)
target_include_directories(pure_nav_perception PUBLIC ${PURE_NAV_TERRAIN_ROOT}/include ${CMAKE_CURRENT_SOURCE_DIR}/../..)

# Pin upstream algorithms in perception/ROG-Map; generate portability edits only
# in the build tree so ROS nodes and original build files remain intact.
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_package(PCL REQUIRED COMPONENTS common)
find_package(yaml-cpp REQUIRED)
set(ROG_MAP_UPSTREAM "${CMAKE_CURRENT_SOURCE_DIR}/../../perception/ROG-Map/rog_map")
set(ROG_MAP_NATIVE "${CMAKE_CURRENT_BINARY_DIR}/rog_map_native")
file(GLOB_RECURSE ROG_MAP_INPUTS CONFIGURE_DEPENDS
    "${ROG_MAP_UPSTREAM}/include/*" "${ROG_MAP_UPSTREAM}/src/*")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    prepare_rog_map.py ${ROG_MAP_INPUTS})
execute_process(COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/prepare_rog_map.py"
    "${ROG_MAP_UPSTREAM}" "${ROG_MAP_NATIVE}"
    COMMAND_ERROR_IS_FATAL ANY)
add_library(pure_nav_rog_map_kernel STATIC
    ${ROG_MAP_NATIVE}/src/rog_map/sliding_map.cpp
    ${ROG_MAP_NATIVE}/src/rog_map/counter_map.cpp
    ${ROG_MAP_NATIVE}/src/rog_map/inf_map.cpp
    ${ROG_MAP_NATIVE}/src/rog_map/esdf_map.cpp
    ${ROG_MAP_NATIVE}/src/rog_map/prob_map.cpp
    ${ROG_MAP_NATIVE}/include/utils/raycaster.cpp)
target_include_directories(pure_nav_rog_map_kernel SYSTEM PUBLIC
    "${ROG_MAP_NATIVE}/include" ${PCL_INCLUDE_DIRS})
target_include_directories(pure_nav_rog_map_kernel PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_definitions(pure_nav_rog_map_kernel PUBLIC ORIGIN_AT_CORNER)
target_compile_options(pure_nav_rog_map_kernel PRIVATE -w)
target_link_libraries(pure_nav_rog_map_kernel PUBLIC ${PCL_LIBRARIES} yaml-cpp)
target_include_directories(pure_nav_perception PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_sources(pure_nav_perception PRIVATE rog_map.cpp dynamic_tracker.cpp)
target_link_libraries(pure_nav_perception PUBLIC pure_nav_core PRIVATE pure_nav_rog_map_kernel pure_nav_config)
target_compile_definitions(pure_nav_perception PRIVATE
    PURE_NAV_ROG_MAP_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/../../../../config/perception/rog_map.yaml")
target_include_directories(pure_nav_perception PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/../..)

if(PURE_NAV_BUILD_TESTS)
    add_executable(test_rog_map test_rog_map.cpp)
    target_link_libraries(test_rog_map PRIVATE pure_nav_perception pure_nav_config)
    target_compile_definitions(test_rog_map PRIVATE
        PURE_NAV_ROG_MAP_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/../../../../config/perception/rog_map.yaml")
    add_test(NAME rog_map COMMAND test_rog_map)
endif()

if(PURE_NAV_BUILD_TESTS)
    add_executable(test_dynamic_tracker test_dynamic_tracker.cpp)
    target_link_libraries(test_dynamic_tracker PRIVATE pure_nav_perception)
    add_test(NAME dynamic_tracker COMMAND test_dynamic_tracker)
endif()
