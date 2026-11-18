# Compatibility aggregate for the full application build. Concrete products are
# configured by the parent build through the bridge subdirectories.
add_library(pure_nav_navigation INTERFACE)
target_link_libraries(pure_nav_navigation INTERFACE pure_nav_core pure_nav_navigation_tools)
target_include_directories(pure_nav_navigation INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR})
foreach(module IN ITEMS planner controller slam perception decision)
    if(TARGET pure_nav_${module})
        target_link_libraries(pure_nav_navigation INTERFACE pure_nav_${module})
    endif()
endforeach()
