"""Install just the MuJoCo C SDK from a local official Linux wheel."""
import argparse
from pathlib import Path
from zipfile import ZipFile

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('wheel', type=Path)
args = parser.parse_args()
prefix = Path(__file__).resolve().parents[2] / 'build/thirdparty/install'
with ZipFile(args.wheel) as wheel:
    library, = [n for n in wheel.namelist() if n.startswith('mujoco/libmujoco.so.')]
    if 'mujoco/plugin/libstl_decoder.so' not in wheel.namelist():
        raise ValueError('Use the Linux MuJoCo 3.6.0 wheel with STL decoder')
    for name in wheel.namelist():
        if name == library:
            dest = prefix / 'lib' / Path(name).name
        elif name == 'mujoco/plugin/libstl_decoder.so':
            dest = prefix / 'lib/libstl_decoder.so'
        elif name.startswith('mujoco/include/mujoco/') and name.endswith('.h'):
            dest = prefix / 'include/mujoco' / Path(name).name
        else:
            continue
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_bytes(wheel.read(name))
config = prefix / 'lib/cmake/mujoco/mujocoConfig.cmake'
config.parent.mkdir(parents=True, exist_ok=True)
config.write_text('''if(NOT TARGET mujoco::mujoco)
  add_library(mujoco::mujoco SHARED IMPORTED)
  set_target_properties(mujoco::mujoco PROPERTIES
    IMPORTED_LOCATION "${CMAKE_CURRENT_LIST_DIR}/../../LIBRARY"
    INTERFACE_COMPILE_DEFINITIONS "PURE_NAV_STL_PLUGIN=\\"${CMAKE_CURRENT_LIST_DIR}/../../libstl_decoder.so\\""
    INTERFACE_INCLUDE_DIRECTORIES "${CMAKE_CURRENT_LIST_DIR}/../../../include")
endif()
'''.replace('/LIBRARY', '/' + Path(library).name))
