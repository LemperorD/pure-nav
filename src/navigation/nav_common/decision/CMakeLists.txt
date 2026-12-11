add_library(pure_nav_decision STATIC goal_command.cpp)
target_include_directories(pure_nav_decision PUBLIC ../..)
target_link_libraries(pure_nav_decision PUBLIC pure_nav_core PRIVATE pure_nav_config)
