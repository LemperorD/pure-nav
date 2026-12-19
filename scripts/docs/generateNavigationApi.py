#!/usr/bin/env python3
"""从公共头更新专题 API 附录与离线 HTML，需要 python3-markdown。"""
from apiDocsCommon import update_reference

HEADERS = [
    'src/core/data/type_alias.hpp',
    'src/core/data/nav_ds.hpp',
    'src/core/factory/abstract.hpp',
    'src/core/factory/navigation_factory.hpp',
    'src/navigation/nav_common/slam.hpp',
    'src/navigation/nav_common/planner.hpp',
    'src/navigation/planner/astar/include/astar_planner/astar_algorithm.hpp',
    'src/navigation/nav_common/controller.hpp',
    'src/navigation/nav_common/map_io.hpp',
    'src/navigation/nav_common/point_cloud.hpp',
    'src/navigation/perception/ROG-Map/rog_map.hpp',
    'src/navigation/perception/M-detector/m_detector.hpp',
    'src/navigation/perception/terrain/dynamic_tracker.hpp',
    'src/navigation/nav_common/dynamic_forecast.hpp',
    'src/navigation/nav_common/runtime/navigation_backend.hpp',
    'src/navigation/nav_common/runtime/navigation_runtime.hpp',
    'src/navigation/nav_common/runtime/navigation_recorder.hpp',
    'src/navigation/nav_common/runtime/livox_input.hpp',
    'src/navigation/nav_common/decision/goal_command.hpp',
    'src/navigation/controller/mpc_controller/mpc.hpp',
    'src/ui/debug_snapshot.hpp',
    'src/core/data/simulation_ds.hpp',
    'src/core/factory/simulation_factory.hpp',
    'src/simulation/simulation.hpp',
    'src/simulation/backends/gazebo_classic/gazebo_classic.hpp',
    'src/simulation/backends/gazebo_sim/gazebo_sim.hpp',
]


def main():
    update_reference('assets/docs/reference/NAVIGATION_API.md', HEADERS, 'Pure Nav · 导航 API 参考')


if __name__ == "__main__":
    main()
