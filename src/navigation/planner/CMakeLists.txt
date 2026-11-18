add_library(pure_nav_planner STATIC
    jps/src/jps_algorithm.cpp jps/src/detail/jps_obstacle.cpp
    jps/src/detail/jps_neighbor.cpp jps/src/detail/jps_jump.cpp)
target_include_directories(pure_nav_planner PUBLIC jps/include)
