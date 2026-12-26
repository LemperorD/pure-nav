#!/usr/bin/env python3
"""Compose original guganav physics assets for the native Gazebo Sim backend.

Normal launches use checked-in expanded robots and need only PyYAML.
Regenerating robots additionally needs the same ``xmacro`` Python package as
the original repo.
"""
from __future__ import annotations

import argparse
import copy
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml

from armor_materials import (apply_calibration_plate, apply_team,
                             remove_calibration_plate, validate_sticker_references)
from prepareGuganavVisuals import visual_uri
from rotating_targets import (extract_official_outposts, inject_outpost,
                              inject_rune, outpost_height_offsets,
                              OUTPOST_RADIUS_M, OUTPOST_SPEED_RADPS,
                              RUNE_SMALL_SPEED_RADPS, write_model_files)
import world_catalog

ROOT = Path(__file__).resolve().parents[2]
ASSETS = ROOT / 'assets/simulation'
ROBOTS = ROOT / 'assets/simulation/robots'
GUGANAV_ROBOTS = ('simulation_robot', 'pb2025_infantry_robot',
                  'pb2025_sentry_robot', 'buaa2026_sentry_robot')
ROBOT_NAMES = GUGANAV_ROBOTS + ('mujoco_sentry_robot',)
WORLD_SPECS = world_catalog.discover_worlds(ROOT)
WORLD_NAMES = tuple(sorted(WORLD_SPECS))


def save_xml(root, path):
    # Drop source indentation so generated output is stable across expansions.
    for element in root.iter():
        if element.text is not None and not element.text.strip():
            element.text = None
        element.tail = None
    ET.indent(root, space='  ')
    path.parent.mkdir(parents=True, exist_ok=True)
    ET.ElementTree(root).write(path, encoding='utf-8', xml_declaration=True)


def _role(robot_name: str) -> str:
    return 'sentry' if 'sentry' in robot_name else 'infantry'


def expand_robots():
    from xmacro.xmacro4sdf import XMLMacro4sdf
    for name in GUGANAV_ROBOTS:
        macro = XMLMacro4sdf()
        macro.parse_uri_fn = lambda uri: str(
            ASSETS / 'models' / uri.removeprefix('model://'))
        macro.set_xml_file(str(ASSETS / 'robots' / f'{name}.sdf.xmacro'))
        macro.generate({'global_initial_color': 'red'})
        root = ET.fromstring(macro.to_string())
        # The native bridge owns chassis and turret actuation. Preserve sensor
        # definitions, replacing incompatible custom Fortress controllers.
        for parent in root.iter():
            for child in list(parent):
                if child.tag == 'plugin':
                    parent.remove(child)
        model = root.find('model')
        model.set('canonical_link', 'chassis')
        height = float(
            ET.parse(ASSETS / 'robots' / f'{name}.sdf.xmacro').getroot()
            .find("xmacro_define_value[@name='chassis_height']").get('value'))
        # Empty helper links are semantic frames, not extra physical bodies.
        model.remove(model.find("link[@name='base_footprint']"))
        model.remove(model.find("joint[@name='base_to_chassis']"))
        frame = ET.SubElement(model, 'frame', name='base_footprint',
                              attached_to='chassis')
        ET.SubElement(frame, 'pose', relative_to='__model__').text = \
            '0 0 0 0 0 0'
        chassis = model.find("link[@name='chassis']")
        ET.SubElement(chassis, 'pose', relative_to='__model__').text = \
            f'0 0 {height} 0 0 0'
        helper_frames = ('gimbal_yaw_odom', 'gimbal_pitch_odom')
        for helper in helper_frames:
            joint = model.find(f"joint[@name='{helper}_joint']")
            frame = ET.SubElement(model, 'frame', name=helper,
                                  attached_to=joint.findtext('parent'))
            frame.append(copy.deepcopy(joint.find('pose')))
            model.remove(joint)
            model.remove(model.find(f"link[@name='{helper}']"))
        for joint in model.findall('joint'):
            parent = joint.find('parent')
            if parent.text in helper_frames:
                parent.text = 'chassis'
        for pose in model.findall('.//pose'):
            pose.attrib.pop('frame', None)
        mid360 = model.find("link[@name='front_mid360']")
        if mid360 is not None:
            visual = ET.SubElement(mid360, 'visual', name='mid360_housing')
            mesh = ET.SubElement(ET.SubElement(visual, 'geometry'), 'mesh')
            ET.SubElement(mesh, 'uri').text = \
                'model://mid360/meshes/mid360.dae'
        # Keep the robot visible to GUI/cameras while excluding its own visuals
        # from GPU lidar, instead of deleting every robot visual as upstream did.
        for visual in model.findall('.//visual'):
            ET.SubElement(visual, 'visibility_flags').text = '2'
            mesh_uri = visual.find('geometry/mesh/uri')
            if mesh_uri is not None:
                mesh_uri.text = visual_uri(mesh_uri.text)
        for sensor in model.findall('.//sensor'):
            for old in list(sensor.findall('ignition_frame_id')):
                sensor.remove(old)
            ray = sensor.find('ray')
            if ray is not None:
                for noise in list(sensor.findall('noise')):
                    sensor.remove(noise)
                    ray.append(noise)
            if ray is not None and sensor.get('type') == 'gpu_lidar':
                ET.SubElement(ray, 'visibility_mask').text = '4294967293'
        # Default expanded source is a red-team robot with official stickers.
        apply_team(model, 'red', _role(name), number=3, asset_root=ASSETS)
        validate_sticker_references(model, ASSETS)
        root.insert(0, ET.Comment(
            'Generated by scripts/simulation/prepareGuganavSimulation.py '
            '(expand-robots); source: assets/simulation/robots. Physical '
            'meshes/inertia retained; helper frames corrected; sensors '
            'preserved.'))
        save_xml(root, ROBOTS / f'{name}.sdf')


def _load_anchors():
    path = ASSETS / 'reference/vision_anchors.yaml'
    return yaml.safe_load(path.read_text())['worlds']


def _spawn_for(world_name, team):
    poses_path = ASSETS / 'reference/spawn_poses.yaml'
    poses = yaml.safe_load(poses_path.read_text())
    if world_name == 'empty':
        return dict(name=f'{team}_standard_robot1', x_pose=0.0, y_pose=0.0,
                    z_pose=.2, yaw=0.0)
    if world_name in poses.get('robots', {}):
        return next(p for p in poses['robots'][world_name]
                    if p['color'] == team)
    anchors = _load_anchors()[world_name][team]
    ego = anchors['ego']
    return dict(name=f'{team}_standard_robot1', x_pose=ego[0],
                y_pose=ego[1], z_pose=ego[2], yaw=ego[5])


def _anchor(world_name, team, key):
    return list(_load_anchors()[world_name][team][key])


def _make_rotor_config(mode, model_name, *, initial_angle=0.0,
                       direction=1, constant_speed=0.0,
                       amplitude=0.0, frequency=0.0, phase=0.0):
    return {
        'mode': mode,
        'model_name': model_name,
        'joint_name': 'spin_joint',
        'initial_angle_rad': float(initial_angle),
        'direction': int(direction),
        'constant_speed_radps': float(constant_speed),
        'amplitude_radps': float(amplitude),
        'frequency_radps': float(frequency),
        'phase_rad': float(phase),
    }


def prepare(world_name, robot_name, team, output, render_sensors=False,
            target_robot=False, target_distance=1.2, *,
            calibration_plate=False, outpost=False, rune=False,
            outpost_height_mode='tiered', outpost_team=None,
            outpost_direction=1, rune_mode='small', rune_team=None,
            rune_direction=1, rune_amplitude=0.9, rune_frequency=1.9,
            rune_phase=0.0, rune_blade_states=None,
            target_model=None, outpost_anchor=None, rune_anchor=None):
    '''Generate a normalized world/config pair. Returns output YAML path.'''
    if team not in ('red', 'blue'):
        raise ValueError('team must be red or blue')
    opponent = 'blue' if team == 'red' else 'red'
    if world_name not in WORLD_SPECS:
        raise ValueError(f'unknown world: {world_name}')
    if robot_name not in ROBOT_NAMES:
        raise ValueError(f'unknown robot: {robot_name}')
    spec = WORLD_SPECS[world_name]
    world = world_catalog.normalize_world(world_catalog.load_world(spec),
                                          spec)
    # The legacy default/ignition worlds embed a placeholder box named robot;
    # the checked-in expanded rmul_2026.sdf entry also embeds a generated robot.
    if spec.adapter == 'legacy':
        for placeholder in list(world.findall("model[@name='robot']")):
            world.remove(placeholder)
    for previous in list(world.findall('model')):
        if previous.get('name') in ('red_standard_robot1',
                                    'blue_standard_robot1',
                                    'autoaim_target_robot'):
            world.remove(previous)

    robot = copy.deepcopy(
        ET.parse(ROBOTS / f'{robot_name}.sdf').getroot().find('model'))
    spawn = _spawn_for(world_name, team)
    robot.set('name', spawn['name'])
    robot.find('pose').text = ' '.join(
        str(spawn[k]) for k in ('x_pose', 'y_pose', 'z_pose')) + \
        f" 0 0 {spawn['yaw']}"
    for sensor in robot.findall('.//sensor'):
        if sensor.get('name') == 'front_mid360_lidar':
            ET.SubElement(sensor, 'topic').text = \
                f"/model/{spawn['name']}/mid360/scan"
        elif sensor.get('name') == 'front_mid360_imu':
            ET.SubElement(sensor, 'topic').text = \
                f"/model/{spawn['name']}/mid360/imu"
    remove_calibration_plate(robot)
    apply_team(robot, team, _role(robot_name), number=3, asset_root=ASSETS)
    validate_sticker_references(robot, ASSETS)
    world.append(robot)

    rotors = []
    if target_robot:
        source_model = target_model or robot_name
        if source_model not in ROBOT_NAMES:
            raise ValueError(f'unknown target robot: {source_model}')
        target = copy.deepcopy(
            ET.parse(ROBOTS / f'{source_model}.sdf').getroot().find('model'))
        target.set('name', 'autoaim_target_robot')
        static = target.find('static')
        if static is None:
            static = ET.SubElement(target, 'static')
        static.text = 'false'
        yaw = float(spawn['yaw'])
        target.find('pose').text = (
            f"{float(spawn['x_pose'])+target_distance*math.cos(yaw)} "
            f"{float(spawn['y_pose'])+target_distance*math.sin(yaw)} "
            f"{spawn['z_pose']} 0 0 {yaw+math.pi}")
        for link in target.findall('link'):
            for sensor in list(link.findall('sensor')):
                link.remove(sensor)
        remove_calibration_plate(target)
        apply_team(target, opponent, _role(source_model), number=3,
                   asset_root=ASSETS)
        validate_sticker_references(target, ASSETS)
        for visual in target.findall('.//visual'):
            flags = visual.find('visibility_flags')
            if flags is not None:
                flags.text = '1'
        if calibration_plate:
            apply_calibration_plate(target, opponent)
        world.append(target)

    outpost_team_value = outpost_team or opponent
    if outpost:
        if world_name == 'rmuc2027_official' and spec.adapter == 'official':
            extracted = extract_official_outposts(world)
            for fit_team, fit in extracted.items():
                name = f'pn_outpost_{fit_team}'
                cx, cy, cz = fit['center']
                model = inject_outpost(
                    world, name, (cx, cy, cz, 0, 0, 0), team=fit_team,
                    height_offsets=fit['heights'], radius=fit['radius'],
                    initial_phase_rad=fit['phase0'])
                rotors.append(_make_rotor_config(
                    'outpost', name, constant_speed=OUTPOST_SPEED_RADPS,
                    direction=outpost_direction))
        else:
            pose = list(outpost_anchor) if outpost_anchor is not None else \
                _anchor(world_name, team, 'outpost')
            name = 'pn_outpost'
            inject_outpost(world, name, pose, team=outpost_team_value,
                           height_mode=outpost_height_mode)
            rotors.append(_make_rotor_config(
                'outpost', name, constant_speed=OUTPOST_SPEED_RADPS,
                direction=outpost_direction))

    rune_team_value = rune_team or opponent
    if rune:
        pose = list(rune_anchor) if rune_anchor is not None else \
            _anchor(world_name, team, 'rune')
        name = 'pn_rune'
        inject_rune(world, name, pose, team=rune_team_value,
                    blade_states=rune_blade_states)
        if rune_mode == 'small':
            rotors.append(_make_rotor_config(
                'rune_small', name,
                constant_speed=RUNE_SMALL_SPEED_RADPS,
                direction=rune_direction))
        elif rune_mode == 'large':
            rotors.append(_make_rotor_config(
                'rune_large', name, direction=rune_direction,
                amplitude=rune_amplitude, frequency=rune_frequency,
                phase=rune_phase))
        else:
            raise ValueError('rune_mode must be small or large')

    world_path = output.with_suffix('.sdf')
    root = ET.Element('sdf', version='1.7')
    root.append(world)
    save_xml(root, world_path)
    config = dict(version=1, backend='gazebosim', world=world_path.name,
                  model=spawn['name'], step_size_s=.001,
                  base_height_m=float(
                      robot.find("link[@name='chassis']/pose").text.split()[2]),
                  chassis_link='chassis', render_sensors=render_sensors)
    if robot.find("link[@name='front_mid360']") is not None:
        config['lidar_link'] = 'front_mid360'
    if rotors:
        config['rotors'] = rotors
    output.write_text(yaml.safe_dump(config, sort_keys=False))
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--world', choices=WORLD_NAMES, default='rmul_2026')
    parser.add_argument('--robot', choices=ROBOT_NAMES,
                        default='simulation_robot')
    parser.add_argument('--target-robot-model', choices=ROBOT_NAMES)
    parser.add_argument('--team', choices=('red', 'blue'), default='red')
    parser.add_argument('--output', type=Path,
                        default=ROOT / 'run/guganav/simulation.yaml')
    parser.add_argument('--expand-robots', action='store_true')
    parser.add_argument('--render-sensors', action='store_true')
    parser.add_argument('--target-robot', action='store_true')
    parser.add_argument('--target-distance', type=float, default=1.2)
    parser.add_argument('--calibration-plate', action='store_true',
                        help='attach legacy solid-color calibration plate')
    parser.add_argument('--outpost', action='store_true',
                        help='inject/replace rotating pn_outpost')
    parser.add_argument('--rune', action='store_true',
                        help='inject rotating pn_rune')
    parser.add_argument('--outpost-height-mode',
                        choices=('equal', 'tiered'), default='tiered')
    parser.add_argument('--outpost-direction', type=int,
                        choices=(-1, 1), default=1)
    parser.add_argument('--outpost-team', choices=('red', 'blue'))
    parser.add_argument('--rune-mode', choices=('small', 'large'),
                        default='small')
    parser.add_argument('--rune-direction', type=int,
                        choices=(-1, 1), default=1)
    parser.add_argument('--rune-team', choices=('red', 'blue'))
    parser.add_argument('--rune-amplitude', type=float, default=0.9)
    parser.add_argument('--rune-frequency', type=float, default=1.9)
    parser.add_argument('--rune-phase', type=float, default=0.0)
    args = parser.parse_args()
    if not .8 <= args.target_distance <= 10:
        parser.error('target-distance must be in [0.8, 10] m')
    if args.expand_robots:
        expand_robots()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    print(prepare(
        args.world, args.robot, args.team, args.output.resolve(),
        args.render_sensors, args.target_robot, args.target_distance,
        calibration_plate=args.calibration_plate, outpost=args.outpost,
        rune=args.rune, outpost_height_mode=args.outpost_height_mode,
        outpost_team=args.outpost_team,
        outpost_direction=args.outpost_direction,
        rune_mode=args.rune_mode, rune_team=args.rune_team,
        rune_direction=args.rune_direction,
        rune_amplitude=args.rune_amplitude,
        rune_frequency=args.rune_frequency, rune_phase=args.rune_phase,
        target_model=args.target_robot_model))


if __name__ == '__main__':
    main()
