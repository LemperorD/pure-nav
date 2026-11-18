get_filename_component(PURE_NAV_TERRAIN_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../perception/terrain" ABSOLUTE)
add_library(pure_nav_perception STATIC
    ${PURE_NAV_TERRAIN_ROOT}/src/persistent_voxel_map.cpp
    ${PURE_NAV_TERRAIN_ROOT}/src/per_frame_height_map.cpp)
target_include_directories(pure_nav_perception PUBLIC ${PURE_NAV_TERRAIN_ROOT}/include ${CMAKE_CURRENT_SOURCE_DIR}/../include)
