find_package(PCL REQUIRED COMPONENTS common)
find_package(yaml-cpp REQUIRED)

# Keep the preserved numerical kernels separate from the core product boundary.
add_library(pure_nav_m_detector_kernel STATIC src/DynObjFilter.cpp src/DynObjCluster.cpp)
target_include_directories(pure_nav_m_detector_kernel SYSTEM PUBLIC include ${PCL_INCLUDE_DIRS})
target_compile_options(pure_nav_m_detector_kernel PRIVATE -w)
target_link_libraries(pure_nav_m_detector_kernel PUBLIC ${PCL_LIBRARIES} yaml-cpp)

add_library(pure_nav_m_detector STATIC m_detector.cpp)
target_include_directories(pure_nav_m_detector PUBLIC ../..)
target_link_libraries(pure_nav_m_detector PUBLIC pure_nav_core PRIVATE pure_nav_m_detector_kernel pure_nav_config)
target_compile_definitions(pure_nav_m_detector PRIVATE
    PURE_NAV_M_DETECTOR_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/../../../../config/perception/m_detector.yaml")
