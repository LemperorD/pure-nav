find_package(PCL REQUIRED COMPONENTS common)
find_package(yaml-cpp REQUIRED)

add_library(pure_nav_rog_map_kernel STATIC
    rog_map/src/rog_map/sliding_map.cpp
    rog_map/src/rog_map/counter_map.cpp
    rog_map/src/rog_map/inf_map.cpp
    rog_map/src/rog_map/esdf_map.cpp
    rog_map/src/rog_map/prob_map.cpp
    rog_map/include/utils/raycaster.cpp)
target_include_directories(pure_nav_rog_map_kernel SYSTEM PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/rog_map/include" ${PCL_INCLUDE_DIRS})
target_compile_definitions(pure_nav_rog_map_kernel PUBLIC ORIGIN_AT_CORNER)
target_compile_options(pure_nav_rog_map_kernel PRIVATE -w)
target_link_libraries(pure_nav_rog_map_kernel PUBLIC ${PCL_LIBRARIES} yaml-cpp)

add_library(pure_nav_rog_map STATIC rog_map.cpp)
target_include_directories(pure_nav_rog_map PUBLIC ../..)
target_link_libraries(pure_nav_rog_map PUBLIC pure_nav_core PRIVATE pure_nav_rog_map_kernel pure_nav_config)
target_compile_definitions(pure_nav_rog_map PRIVATE
    PURE_NAV_ROG_MAP_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/../../../../config/perception/rog_map.yaml")
