"""Generate a ROS-free build copy; the pinned upstream source stays unchanged."""
import re
import shutil
import sys
from pathlib import Path

source, output = map(Path, sys.argv[1:])
shutil.copytree(source / 'include', output / 'include', dirs_exist_ok=True)
shutil.copytree(source / 'src', output / 'src', dirs_exist_ok=True)

def edit(name, transform):
    path = output / name
    path.write_text(transform(path.read_text()))

edit('include/utils/common_lib.hpp', lambda s: s.replace('#include <ros/ros.h>', '#include <mutex>').replace('#include <pcl_conversions/pcl_conversions.h>', ''))
# Keep upstream parameter names, derived dimensions, log odds and inflation tables.
edit('include/rog_map/rog_map_core/config.hpp', lambda s: s.replace('#include <utils/common_lib.hpp>', '#include <utils/common_lib.hpp>\n#include "native_parameters.hpp"').replace('ros::NodeHandle', 'pure::perception::NativeParameters').replace('ROS_ERROR(', 'throw std::invalid_argument('))
edit('include/rog_map/esdf_map.h', lambda s: re.sub(r'#include <(?:sensor_msgs|visualization_msgs)/[^>]+>\n', '', re.sub(r'        void visEDTGrad\(.*?\n    private:', '    private:', s, flags=re.S)))

def remove_visualization(s):
    for name in ('getESDFOccPC2', 'getPositiveESDFPC2', 'getNegativeESDFPC2'):
        start = s.index('    void ESDFMap::' + name)
        brace = s.index('{', start)
        end, depth = brace + 1, 1
        while depth:
            depth += (s[end] == '{') - (s[end] == '}')
            end += 1
        s = s[:start] + s[end:]
    return s
edit('src/rog_map/esdf_map.cpp', remove_visualization)
# Upstream function-static guards couple all instances and prevent session resets.
# Also omit blind clearing around the first pose: unobserved voxels stay unknown.
def fix_lifecycle(s):
    s = re.sub(r'    static bool init_once\{false\};.*?    init_once = true;', '', s, count=1, flags=re.S)
    start = s.index('    /* For the first frame, clear all unknown around the robot */')
    end = s.index('\nGridType ProbMap::getGridType', start)
    return s[:start] + '}\n' + s[end:]
edit('src/rog_map/prob_map.cpp', fix_lifecycle)
