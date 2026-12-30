"""Check actual Gazebo joint feedback and moving links on both sides of UC."""
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile

import yaml

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts/simulation'))
import arena


def verify_motion(records, expect_rune=True):
    first, last = records[0], records[-1]
    start = {r['model_name']: r for r in first['rotors']}
    end = {r['model_name']: r for r in last['rotors']}
    kinds = ('outpost', 'rune') if expect_rune else ('outpost',)
    expected = {f'pn_{kind}_{side}' for kind in kinds
                for side in ('red', 'blue')}
    assert set(start) == set(end) == expected
    for name, a in start.items():
        b = end[name]
        dt = b['simulation_time_s'] - a['simulation_time_s']
        assert dt > 0.2
        outpost = 'outpost' in name
        speed = 0.8 * math.pi if outpost else math.pi / 3
        measured = (b['measured_angle_rad'] - a['measured_angle_rad']) / dt
        assert abs(measured - speed) < 0.01, (name, measured)
        # A spinning joint alone does not prove that the targets move with it.
        before = {link['name']: link['pose']['position'] for link in a['links']}
        after = {link['name']: link['pose']['position'] for link in b['links']}
        assert math.dist(before['rotor'], after['rotor']) < 1e-5
        for i in range(3 if outpost else 5):
            part = f'armor_{i}' if outpost else f'blade_{i}'
            assert math.dist(before[part], after[part]) > 0.08, (name, part)
            if outpost:
                assert abs(before[part][2] - after[part][2]) < 1e-5
        print(f'{name}: {measured:.6f} rad/s')


def main(binary):
    settings = yaml.safe_load((ROOT / 'config/simulation/arena.yaml').read_text())
    settings.update(backend='gazebosim', blue_count=0)
    with tempfile.TemporaryDirectory(prefix='pure-nav-rotors-') as tmp:
        for world in ('rmuc_2026', 'rmuc2027_official', 'rmuc2027_mjarena'):
            if world not in arena.sim.WORLD_NAMES:
                print(f'Skipping uninstalled local arena {world}')
                continue
            settings['world'] = world
            directory = Path(tmp) / world
            config = arena.generate(settings, directory, render=False)
            log = directory / 'rotors.jsonl'
            subprocess.run([
                binary, '--config', str(config), '--duration', '0.4', '--fast',
                '--autoaim-config', str(ROOT / 'config/simulation/autoaim.yaml'),
                '--autoaim-snapshot', str(directory / 'aim.json'),
                '--autoaim-log', str(log)], check=True, timeout=120)
            verify_motion([json.loads(line) for line in log.read_text().splitlines()],
                          expect_rune=(world != 'rmuc2027_mjarena'))


if __name__ == '__main__':
    main(sys.argv[1])
