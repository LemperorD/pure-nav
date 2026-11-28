"""Load every original world and robot with actual native physics and scans."""
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
spec = importlib.util.spec_from_file_location('prepare_sim', ROOT / 'scripts/prepareGuganavSimulation.py')
prepare = importlib.util.module_from_spec(spec)
spec.loader.exec_module(prepare)

with tempfile.TemporaryDirectory(prefix='pure-nav-guganav-') as directory:
    directory = Path(directory)
    default = prepare.prepare('rmul_2026', 'simulation_robot', 'red', directory / 'sim.yaml')
    assert default.with_suffix('.sdf').read_bytes() == (ROOT / 'assets/simulation/rmul_2026.sdf').read_bytes()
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
    # Each world plus all alternative robots, including a rotated blue spawn.
    cases = [(world, 'simulation_robot', 'red') for world in prepare.WORLD_NAMES]
    cases += [('rmul_2026', robot, 'red') for robot in prepare.ROBOT_NAMES[1:]]
    cases += [('rmul_2026', 'simulation_robot', 'blue')]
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
        print(f'PASS {world}/{robot}/{team}', flush=True)
