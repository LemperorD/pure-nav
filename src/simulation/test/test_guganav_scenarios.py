"""Load every original world and robot with actual native physics and scans."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[3]
MAPS = ROOT / 'assets/simulation/maps'
sys.path.insert(0, str(ROOT / 'scripts/simulation'))
import prepareGuganavSimulation as prepare


def pgm_size(path):
    with path.open('rb') as source:
        magic = source.readline().strip()
        if magic not in (b'P2', b'P5'):
            raise ValueError(f'unsupported PGM magic: {path}')
        tokens = []
        while len(tokens) < 2:
            line = source.readline()
            if not line:
                raise ValueError(f'truncated PGM header: {path}')
            if line.lstrip().startswith(b'#'):
                continue
            tokens.extend(line.split())
        return int(tokens[0]), int(tokens[1])


with tempfile.TemporaryDirectory(prefix='pure-nav-guganav-') as directory:
    directory = Path(directory)
    default = prepare.prepare('rmul_2026', 'lidar_chassis_robot', 'red', directory / 'sim.yaml')
    assert default.with_suffix('.sdf').read_bytes() == (ROOT / 'assets/simulation/fixtures/rmul_2026.sdf').read_bytes()
    # Check all combinations and both team spawn choices without launching ROS.
    for world in prepare.WORLD_NAMES:
        for robot in prepare.ROBOT_NAMES:
            for team in ('red', 'blue'):
                path = prepare.prepare(world, robot, team, directory / 'sim.yaml')
                config = yaml.safe_load(path.read_text())
                assert config['backend'] == 'gazebosim'
                sdf = ET.parse(path.with_suffix('.sdf')).getroot()
                model = sdf.find(f"world/model[@name='{team}_standard_robot1']")
                assert model is not None and model.findall('joint')
                assert model.find('.//sensor') is not None
                assert model.get('canonical_link') == 'chassis'
                assert model.find("link[@name='base_footprint']") is None
                assert model.find("frame[@name='base_footprint']") is not None
                assert all(p.get('name', '').startswith('gz::sim::') for p in sdf.findall('.//plugin'))
    target_config=prepare.prepare('rmuc_2026','lidar_chassis_robot','red',directory/'target.yaml',False,True)
    target=ET.parse(target_config.with_suffix('.sdf')).getroot().find("world/model[@name='autoaim_target_robot']")
    assert target is not None and target.find('static').text=='false'
    assert target.find('.//sensor') is None
    assert target.find(".//visual[@name='autoaim_calibration_armor']") is None
    assert all(v.findtext('visibility_flags','1')=='1' for v in target.findall('.//visual'))
    plate_config=prepare.prepare('rmuc_2026','lidar_chassis_robot','red',directory/'target_plate.yaml',False,True,calibration_plate=True)
    plate_target=ET.parse(plate_config.with_suffix('.sdf')).getroot().find("world/model[@name='autoaim_target_robot']")
    assert plate_target.find(".//visual[@name='autoaim_calibration_armor']") is not None
    # Each world plus all alternative robots, including a rotated blue spawn.
    cases = [(world, 'lidar_chassis_robot', 'red') for world in prepare.WORLD_NAMES]
    cases += [('rmul_2026', robot, 'red') for robot in prepare.ROBOT_NAMES[1:]]
    cases += [('rmul_2026', 'lidar_chassis_robot', 'blue')]
    for world, robot, team in cases:
        path = prepare.prepare(world, robot, team, directory / 'sim.yaml')
        snapshot = directory / 'snapshot.json'
        result = subprocess.run([sys.argv[1], '--config', str(path), '--duration', '.2',
                                 '--fast', '--snapshot', str(snapshot)],
                                capture_output=True, text=True, timeout=30)
        assert result.returncode == 0, f'{world}/{robot}/{team}:\n{result.stdout}\n{result.stderr}'
        report = json.loads(result.stdout.strip().splitlines()[-1])
        assert all(-100 < v < 100 for v in report['position']), report
        data = json.loads(snapshot.read_text())
        assert data['map']['points'], (world, robot, 'no physical scan returns')
        # 先验二维底图必须与仿真 Map=World 地形落在同一画布范围内。原 guganav
        # 地图来自出生时 odom 原点，纯展示也会出现底图与车辆/地形错位。
        map_path = MAPS / f'{world}.yaml'
        if map_path.is_file():
            meta = yaml.safe_load(map_path.read_text())
            width, height = pgm_size(MAPS / meta['image'])
            resolution = float(meta['resolution'])
            origin_x, origin_y, _ = meta['origin']
            points = data['surface']['points']
            surface_x0 = min(point[0] for point in points)
            surface_x1 = max(point[0] for point in points)
            surface_y0 = min(point[1] for point in points)
            surface_y1 = max(point[1] for point in points)
            overlap_x = (min(origin_x + width * resolution, surface_x1)
                         - max(origin_x, surface_x0))
            overlap_y = (min(origin_y + height * resolution, surface_y1)
                         - max(origin_y, surface_y0))
            assert overlap_x > .85 * (surface_x1 - surface_x0), (world, 'map x misaligned')
            assert overlap_y > .85 * (surface_y1 - surface_y0), (world, 'map y misaligned')
        # 根坐标来自导航初始化，不能由物理桥接层伪造。运动/蓝方 yaw 后
        # 足底与状态仍在同一参考系，点云、地形也必须明确保持 Map。
        frames = {frame['name']: frame for frame in data['frames']}
        assert data['state']['frame'] == data['map']['frame'] == data['surface']['frame'] == 1
        for name in ('map', 'odom'):
            assert frames[name]['position'] == [0, 0, 0]
            assert frames[name]['orientation'] == [0, 0, 0, 1]
        assert all(abs(a-b) < 1e-8 for a, b in zip(
            data['state']['position'], frames['base_footprint']['position']))
        assert all(abs(a-b) < 1e-8 for a, b in zip(
            data['state']['orientation'], frames['base_footprint']['orientation']))
        print(f'PASS {world}/{robot}/{team}', flush=True)
