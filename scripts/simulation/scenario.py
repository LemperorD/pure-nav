#!/usr/bin/env python3
"""Generate controlled E2 dynamic-obstacle Gazebo scenes.

Scenes use the real sentry CAD model (lidar_bigyaw_robot.sdf) as ego and the
lidar_chassis_robot as the physically driven target. GPU lidar is enabled
(render_sensors: true) and all target/fixture visuals are visible to the lidar
mask while ego self visuals keep visibility_flags=2.
"""
import argparse
import copy
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[2]
ASSETS = ROOT / 'assets' / 'simulation'
ROBOTS = ASSETS / 'robots'
WORLDS = ASSETS / 'worlds'

EGO_MODEL = 'red_sentry'
TARGET_MODEL = 'dynamic_infantry'

FIXTURES = [
    # wall / pillar / baffle as specified by the architecture design. Placed
    # outside the ego->target sightline so visibility recall is not dominated
    # by permanent occlusion; they remain within lidar range as static clutter.
    ('fixture_wall', 'box', (8.0, 0.0, 0.75), (0.15, 10.0, 1.5),
     (0.55, 0.57, 0.60, 1.0)),
    ('fixture_pillar_pos', 'cylinder', (4.0, 3.5, 0.6), (0.18, 1.2),
     (0.62, 0.45, 0.30, 1.0)),
    ('fixture_pillar_neg', 'cylinder', (4.0, -3.5, 0.6), (0.18, 1.2),
     (0.62, 0.45, 0.30, 1.0)),
    ('fixture_baffle', 'box', (3.0, 3.0, 0.45), (0.12, 1.1, 0.9),
     (0.35, 0.55, 0.62, 1.0)),
]

SCENARIOS = {
    'E2-A2': {
        'description': '纯静态夹具 + 本车原地小陀螺 2.5 rad/s',
        'ego_pattern': 'spin',
        'spin_rate_radps': 2.5,
        'ego_speed_mps': 0.0,
        'warmup_s': 3.0,
        'collect_s': 20.0,
        'target': None,
    },
    'E2-A3': {
        'description': '纯静态夹具 + 本车平移叠加小陀螺',
        'ego_pattern': 'translate_spin',
        'spin_rate_radps': 2.5,
        'ego_speed_mps': 0.08,
        'warmup_s': 3.0,
        'collect_s': 20.0,
        'target': None,
    },
    'E2-A4': {
        'description': '静止步兵机器人 + 本车平移叠加小陀螺',
        'ego_pattern': 'translate_spin',
        'spin_rate_radps': 2.5,
        'ego_speed_mps': 0.08,
        'warmup_s': 3.0,
        'collect_s': 20.0,
        'target': {
            'motion': 'stationary',
            'center_m': [5.0, 0.0, 0.0],
            'amplitude_m': 0.0,
            'angular_frequency_radps': 0.5,
            'phase_rad': 0.0,
            'max_speed_mps': 1.0,
            'heading_rad': 0.0,
            'linear_speed_mps': 0.2,
            'stop_duration_s': 3.0,
            'expected_dynamic': False,
        },
    },
    'E2-B1': {
        'description': '横穿步兵机器人 y=2.8 sin(0.5t) + 本车平移叠加小陀螺',
        'ego_pattern': 'translate_spin',
        'spin_rate_radps': 2.5,
        'ego_speed_mps': 0.08,
        'warmup_s': 3.0,
        'collect_s': 25.0,
        'target': {
            'motion': 'sinusoidal_crossing',
            'center_m': [5.0, 0.0, 0.0],
            'amplitude_m': 2.8,
            'angular_frequency_radps': 0.5,
            'phase_rad': 0.0,
            'max_speed_mps': 2.0,
            'heading_rad': math.pi / 2.0,
            'linear_speed_mps': 0.2,
            'stop_duration_s': 3.0,
            'expected_dynamic': True,
        },
    },
    'E2-B2': {
        'description': '圆周步兵机器人 R=1.0 m + 本车原地小陀螺',
        'ego_pattern': 'spin',
        'spin_rate_radps': 2.5,
        'ego_speed_mps': 0.0,
        'warmup_s': 3.0,
        'collect_s': 25.0,
        'target': {
            'motion': 'circular',
            'center_m': [5.0, 0.0, 0.0],
            'amplitude_m': 1.0,
            'angular_frequency_radps': 1.0,
            'phase_rad': 0.0,
            'max_speed_mps': 1.5,
            'heading_rad': 0.0,
            'linear_speed_mps': 0.2,
            'stop_duration_s': 3.0,
            'expected_dynamic': True,
        },
    },
    'E2-B3': {
        'description': '慢速启停步兵机器人 0.2 m/s 端点停 3 s + 本车运动',
        'ego_pattern': 'translate_spin',
        'spin_rate_radps': 2.5,
        'ego_speed_mps': 0.08,
        'warmup_s': 3.0,
        'collect_s': 30.0,
        'target': {
            'motion': 'stop_and_go',
            'center_m': [5.0, 0.0, 0.0],
            'amplitude_m': 2.0,
            'angular_frequency_radps': 0.5,
            'phase_rad': 0.0,
            'max_speed_mps': 0.5,
            'heading_rad': math.pi / 2.0,
            'linear_speed_mps': 0.2,
            'stop_duration_s': 3.0,
            'expected_dynamic': True,
        },
    },
}


def child(parent, tag, text):
    elem = ET.SubElement(parent, tag)
    elem.text = str(text)
    return elem


def pose_text(values):
    return ' '.join(f'{float(v):.9g}' for v in values)


def add_fixture(world, name, kind, center, dimensions, color):
    model = ET.SubElement(world, 'model', name=name)
    child(model, 'static', 'true')
    child(model, 'pose', pose_text([center[0], center[1], center[2], 0, 0, 0]))
    link = ET.SubElement(model, 'link', name='link')
    for tag in ('visual', 'collision'):
        item = ET.SubElement(link, tag, name=f'{tag}_geometry')
        geometry = ET.SubElement(item, 'geometry')
        if kind == 'box':
            box = ET.SubElement(geometry, 'box')
            child(box, 'size', pose_text(dimensions))
        elif kind == 'cylinder':
            cylinder = ET.SubElement(geometry, 'cylinder')
            child(cylinder, 'radius', dimensions[0])
            child(cylinder, 'length', dimensions[1])
        else:
            raise ValueError(kind)
        if tag == 'visual':
            material = ET.SubElement(item, 'material')
            child(material, 'ambient', pose_text(color))
            child(material, 'diffuse', pose_text(color))
            child(material, 'specular', '0.1 0.1 0.1 1')
            child(item, 'visibility_flags', '1')


def load_world_template(world_name):
    root = ET.Element('sdf', version='1.7')
    world = ET.SubElement(root, 'world', name=world_name)
    child(world, 'gravity', '0 0 -9.81')
    physics = ET.SubElement(world, 'physics', name='default', type='ignored')
    child(physics, 'max_step_size', '0.001')
    child(physics, 'real_time_factor', '1')
    scene = ET.SubElement(world, 'scene')
    child(scene, 'ambient', '0.6 0.6 0.6 1')
    child(scene, 'background', '0.35 0.38 0.42 1')
    child(scene, 'shadows', 'false')
    light = ET.SubElement(world, 'light', type='directional', name='sun')
    child(light, 'cast_shadows', 'false')
    child(light, 'pose', '0 0 10 0 0 0')
    child(light, 'diffuse', '0.9 0.9 0.9 1')
    child(light, 'specular', '0.2 0.2 0.2 1')
    child(light, 'direction', '-0.3 0.2 -1')
    ground = ET.SubElement(world, 'model', name='ground_plane')
    child(ground, 'static', 'true')
    glink = ET.SubElement(ground, 'link', name='link')
    for tag in ('collision', 'visual'):
        item = ET.SubElement(glink, tag, name=tag)
        plane = ET.SubElement(ET.SubElement(item, 'geometry'), 'plane')
        child(plane, 'normal', '0 0 1')
        child(plane, 'size', '100 100')
        if tag == 'visual':
            mat = ET.SubElement(item, 'material')
            child(mat, 'ambient', '0.5 0.5 0.5 1')
            child(mat, 'diffuse', '0.6 0.6 0.6 1')
    for system, filename in [
        ('Physics', 'physics'),
        ('UserCommands', 'user-commands'),
        ('SceneBroadcaster', 'scene-broadcaster'),
        ('Sensors', 'sensors'),
        ('Imu', 'imu'),
    ]:
        plugin = ET.SubElement(
            world, 'plugin', filename=f'gz-sim-{filename}-system',
            name=f'gz::sim::systems::{system}')
        if system == 'Sensors':
            child(plugin, 'render_engine', 'ogre2')
    for fixture in FIXTURES:
        add_fixture(world, *fixture)
    return root, world


def initial_target_pose(target):
    center = target['center_m']
    motion = target['motion']
    if motion == 'stationary':
        return [center[0], center[1], 0.05, 0.0, 0.0, target['heading_rad']]
    if motion == 'sinusoidal_crossing':
        y = center[1] + target['amplitude_m'] * math.sin(target['phase_rad'])
        return [center[0], y, 0.05, 0.0, 0.0, target['heading_rad']]
    if motion == 'circular':
        theta = target['phase_rad']
        x = center[0] + target['amplitude_m'] * math.cos(theta)
        y = center[1] + target['amplitude_m'] * math.sin(theta)
        return [x, y, 0.05, 0.0, 0.0,
                target['heading_rad'] + theta + math.pi / 2.0]
    if motion == 'stop_and_go':
        return [center[0], center[1] - target['amplitude_m'], 0.05, 0.0, 0.0,
                target['heading_rad']]
    if motion == 'linear_ping_pong':
        return [center[0] - target['amplitude_m'], center[1], 0.05, 0.0, 0.0,
                target['heading_rad']]
    raise ValueError(motion)


def prepare_ego():
    model = ET.parse(ROBOTS / 'lidar_bigyaw_robot.sdf').getroot().find('model')
    assert model is not None
    model = copy.deepcopy(model)
    model.set('name', EGO_MODEL)
    child(model, 'pose', '0 0 0.05 0 0 0')
    for visual in model.findall('.//visual'):
        flags = visual.find('visibility_flags')
        if flags is None:
            flags = ET.SubElement(visual, 'visibility_flags')
        flags.text = '2'
    lidar = model.find(".//sensor[@name='front_mid360_lidar']")
    assert lidar is not None and lidar.get('type') == 'gpu_lidar'
    for old in list(lidar.findall('topic')):
        lidar.remove(old)
    child(lidar, 'topic', f'/model/{EGO_MODEL}/mid360/scan')
    imu = model.find(".//sensor[@name='front_mid360_imu']")
    if imu is not None:
        for old in list(imu.findall('topic')):
            imu.remove(old)
        child(imu, 'topic', f'/model/{EGO_MODEL}/mid360/imu')
    return model


def prepare_target(target_cfg):
    model = ET.parse(ROBOTS / 'lidar_chassis_robot.sdf').getroot().find(
        'model')
    assert model is not None
    model = copy.deepcopy(model)
    model.set('name', TARGET_MODEL)
    # Remove all model/link sensors and plugins to avoid topic conflicts.
    for parent in list(model.iter()):
        for element in list(parent):
            if element.tag in ('sensor', 'plugin'):
                parent.remove(element)
    for old in list(model.findall('pose')):
        model.remove(old)
    pose = initial_target_pose(target_cfg)
    child(model, 'pose', pose_text(pose))
    visible_visuals = 0
    for visual in model.findall('.//visual'):
        flags = visual.find('visibility_flags')
        if flags is None:
            flags = ET.SubElement(visual, 'visibility_flags')
        # Bit 0 must be set so the ego lidar visibility_mask (0xFFFFFFFD,
        # excluding selectable bit 1) sees the target.
        flags.text = '1'
        visible_visuals += 1
    assert visible_visuals > 0
    return model


def save_xml(root, path):
    for element in root.iter():
        if element.text is not None and not element.text.strip():
            element.text = None
        element.tail = None
    ET.indent(root, space='  ')
    path.parent.mkdir(parents=True, exist_ok=True)
    ET.ElementTree(root).write(path, encoding='utf-8', xml_declaration=True)


def generate(name, output):
    spec = SCENARIOS[name]
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    root, world = load_world_template(f'e2_{name.replace("-", "_")}')
    world.append(prepare_ego())
    target_cfg = spec['target']
    if target_cfg is not None:
        world.append(prepare_target(target_cfg))
    world_path = output / f'{name}.sdf'
    save_xml(root, world_path)

    config = {
        'version': 1,
        'backend': 'gazebosim',
        'world': world_path.name,
        'model': EGO_MODEL,
        'step_size_s': 0.001,
        'base_height_m': 0.037,
        'chassis_link': 'chassis',
        'lidar_link': 'front_mid360',
        'render_sensors': True,
        'navigation_envelope': {
            'length_m': 0.668,
            'width_m': 0.668,
            'height_m': 0.46,
        },
    }
    if target_cfg is not None:
        config['scenario'] = {
            'enabled': True,
            'actors': [{
                'model': TARGET_MODEL,
                'chassis_link': 'chassis',
                'motion': target_cfg['motion'],
                'center_m': target_cfg['center_m'],
                'amplitude_m': target_cfg['amplitude_m'],
                'angular_frequency_radps':
                    target_cfg['angular_frequency_radps'],
                'phase_rad': target_cfg['phase_rad'],
                'max_speed_mps': target_cfg['max_speed_mps'],
                'heading_rad': target_cfg['heading_rad'],
                'linear_speed_mps': target_cfg['linear_speed_mps'],
                'stop_duration_s': target_cfg['stop_duration_s'],
            }],
        }
    config_path = output / f'{name}.yaml'
    config_path.write_text(yaml.safe_dump(config, sort_keys=False))

    total_duration = spec['warmup_s'] + spec['collect_s']
    meta = {
        'id': name,
        'description': spec['description'],
        'world': world_path.name,
        'config': config_path.name,
        'ego_model': EGO_MODEL,
        'ego_pattern': spec['ego_pattern'],
        'spin_rate_radps': spec['spin_rate_radps'],
        'ego_speed_mps': spec['ego_speed_mps'],
        'warmup_s': spec['warmup_s'],
        'collect_s': spec['collect_s'],
        'duration_s': total_duration,
        'render_sensors': True,
        'lidar_link': 'front_mid360',
        'target_model': TARGET_MODEL if target_cfg is not None else None,
        'target_motion': (target_cfg['motion'] if target_cfg is not None
                          else None),
        'expected_dynamic': (bool(target_cfg['expected_dynamic'])
                             if target_cfg is not None else False),
        'static_target': (target_cfg is not None
                          and not target_cfg['expected_dynamic']),
        'fixtures': [{
            'name': f[0], 'kind': f[1], 'center': f[2],
            'dimensions': f[3],
        } for f in FIXTURES],
    }
    (output / f'{name}.json').write_text(json.dumps(meta, indent=2) + '\n')
    return meta


def main():
    parser = argparse.ArgumentParser(
        description='Generate E2 dynamic obstacle Gazebo scenes')
    parser.add_argument('--output', help='output directory for scenes')
    parser.add_argument('--scenario', action='append',
                        choices=sorted(SCENARIOS),
                        help='scenario id to generate (repeatable)')
    parser.add_argument('--all', action='store_true',
                        help='generate all E2 A/B scenarios')
    parser.add_argument('--list', action='store_true')
    args = parser.parse_args()
    if args.list:
        for name, spec in SCENARIOS.items():
            print(f'{name}: {spec["description"]}')
        return 0
    if not args.output:
        parser.error('--output is required unless --list is used')
    names = args.scenario or []
    if args.all:
        names = sorted(SCENARIOS)
    if not names:
        parser.error('select --scenario NAME or --all')
    for name in names:
        meta = generate(name, args.output)
        print(f'generated {name}: {meta["description"]}')


if __name__ == '__main__':
    raise SystemExit(main())
