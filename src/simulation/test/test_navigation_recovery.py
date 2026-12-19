"""Exercise stall confirmation, wall-normal retreat and replanning in Gazebo."""

import json
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET


def static_box(world, name, x, z, size):
    model = ET.SubElement(world, 'model', name=name)
    ET.SubElement(model, 'static').text = 'true'
    ET.SubElement(model, 'pose').text = f'{x} 0 {z} 0 0 0'
    link = ET.SubElement(model, 'link', name='body')
    collision = ET.SubElement(link, 'collision', name='collision')
    geometry = ET.SubElement(collision, 'geometry')
    ET.SubElement(ET.SubElement(geometry, 'box'), 'size').text = size


root = Path(__file__).resolve().parents[3]
with tempfile.TemporaryDirectory(prefix='pure-nav-recovery-') as directory:
    config = Path(directory) / 'simulation.yaml'
    subprocess.run([sys.executable, str(root / 'scripts/simulation/prepareGuganavSimulation.py'),
                    '--world', 'empty', '--output', str(config)],
                   check=True, capture_output=True, timeout=10)
    sdf = config.with_suffix('.sdf')
    tree = ET.parse(sdf)
    world = tree.getroot().find('world')
    world.remove(world.find("model[@name='ground_plane']"))
    static_box(world, 'floor', 0, -.1, '8 8 .2')
    # The settled chassis starts next to the face at x=0.2 and its
    # navigation footprint overlaps the wall's collision geometry.
    static_box(world, 'wall', .4, .2, '.4 4 .4')
    tree.write(sdf)

    result = subprocess.run(
        [sys.argv[1], '--config', str(config), '--goal', '-1.2', '0',
         '--duration', '16', '--fast', '--trace', '--require-arrival',
         '--snapshot', str(Path(directory) / 'navigation.json')],
        capture_output=True, text=True, timeout=55)
    assert result.returncode == 0, result.stdout[-2000:] + result.stderr[-4000:]
    events = re.findall(r'^recovery=(\w+) tick=(\d+) position=(.+)$',
                        result.stderr, re.MULTILINE)
    assert [event[0] for event in events] == [
        'checking_stall', 'backing_off', 'replanning', 'tracking'], events
    assert int(events[1][1]) - int(events[0][1]) >= 30, events
    retreat_start = [float(value) for value in events[1][2].split()]
    replan_start = [float(value) for value in events[2][2].split()]
    assert replan_start[0] < retreat_start[0] - .2, events
    assert abs(replan_start[1] - retreat_start[1]) < .05, events
    report = json.loads(result.stdout.strip().splitlines()[-1])
    assert report['arrived'] and report['goal_distance_m'] < .2, report
    print('Stalled next to a wall, retreated along its normal, and reached the original goal.')
