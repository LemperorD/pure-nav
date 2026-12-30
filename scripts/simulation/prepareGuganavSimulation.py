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
                              inject_rune, inject_static_pillar,
                              outpost_height_offsets,
                              strip_official_static_targets,
                              OUTPOST_RADIUS_M, OUTPOST_SPEED_RADPS,
                              RUNE_SMALL_SPEED_RADPS, write_model_files)
import world_catalog

ROOT = Path(__file__).resolve().parents[2]
ASSETS = ROOT / 'assets/simulation'
ROBOTS = ROOT / 'assets/simulation/robots'
GUGANAV_ROBOTS = ('lidar_chassis_robot',)
ROBOT_NAMES = GUGANAV_ROBOTS + ('lidar_bigyaw_robot',)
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


def _identity():
    return [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]


def _matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)]
            for i in range(4)]


def _rigid_inverse(m):
    rt = [[m[j][i] for j in range(3)] for i in range(3)]
    inv = _identity()
    for i in range(3):
        for j in range(3):
            inv[i][j] = rt[i][j]
        inv[i][3] = -(rt[i][0] * m[0][3] + rt[i][1] * m[1][3]
                      + rt[i][2] * m[2][3])
    return inv


def _axis_rotation(axis, angle):
    c, s = math.cos(angle), math.sin(angle)
    if axis == 'x':
        return [[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1]]
    if axis == 'y':
        return [[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1]]
    return [[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]


def _pose_to_matrix(text):
    values = [float(v) for v in (text or '0 0 0 0 0 0').split()]
    if len(values) < 6:
        values = values + [0.0] * (6 - len(values))
    x, y, z, roll, pitch, yaw = values[:6]
    matrix = _matmul(_axis_rotation('z', yaw),
                     _matmul(_axis_rotation('y', pitch),
                             _axis_rotation('x', roll)))
    matrix[0][3], matrix[1][3], matrix[2][3] = x, y, z
    return matrix


def _matrix_to_pose_text(matrix):
    r = matrix
    pitch = math.asin(max(-1.0, min(1.0, -r[2][0])))
    if abs(math.cos(pitch)) > 1e-8:
        roll = math.atan2(r[2][1], r[2][2])
        yaw = math.atan2(r[1][0], r[0][0])
    else:
        roll = 0.0
        yaw = math.atan2(-r[0][1], r[1][1])
    return ' '.join(f'{v:.12g}' for v in
                    (r[0][3], r[1][3], r[2][3], roll, pitch, yaw))


def _matrix_to_quaternion(matrix):
    r = matrix
    trace = r[0][0] + r[1][1] + r[2][2]
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (r[2][1] - r[1][2]) / s
        y = (r[0][2] - r[2][0]) / s
        z = (r[1][0] - r[0][1]) / s
    elif r[0][0] > r[1][1] and r[0][0] > r[2][2]:
        s = math.sqrt(1.0 + r[0][0] - r[1][1] - r[2][2]) * 2.0
        w = (r[2][1] - r[1][2]) / s
        x = 0.25 * s
        y = (r[0][1] + r[1][0]) / s
        z = (r[0][2] + r[2][0]) / s
    elif r[1][1] > r[2][2]:
        s = math.sqrt(1.0 + r[1][1] - r[0][0] - r[2][2]) * 2.0
        w = (r[0][2] - r[2][0]) / s
        x = (r[0][1] + r[1][0]) / s
        y = 0.25 * s
        z = (r[1][2] + r[2][1]) / s
    else:
        s = math.sqrt(1.0 + r[2][2] - r[0][0] - r[1][1]) * 2.0
        w = (r[1][0] - r[0][1]) / s
        x = (r[0][2] + r[2][0]) / s
        y = (r[1][2] + r[2][1]) / s
        z = 0.25 * s
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    return [x / norm, y / norm, z / norm, w / norm]


def _pose_yaml(matrix):
    q = _matrix_to_quaternion(matrix)
    return {
        'position_m': [matrix[0][3], matrix[1][3], matrix[2][3]],
        'orientation_xyzw': q,
    }


def _model_frames(model):
    nodes = {}
    for tag in ('link', 'joint', 'frame'):
        for element in model.findall(tag):
            name = element.get('name')
            pose = element.find('pose')
            ref = pose.get('relative_to') if pose is not None else None
            if ref is None:
                if tag == 'joint':
                    ref = element.findtext('child')
                elif tag == 'frame':
                    ref = element.get('attached_to')
            nodes[name] = {
                'tag': tag,
                'matrix': _pose_to_matrix(pose.text if pose is not None
                                          else None),
                'ref': ref,
            }
    cache = {}

    def resolve(name):
        if name in cache:
            return cache[name]
        if name in (None, '__model__', 'world'):
            return _identity()
        if name not in nodes:
            raise ValueError(f'unknown SDF frame reference: {name}')
        node = nodes[name]
        ref = node['ref']
        # SDF link poses default to model coordinates, joints to child coordinates.
        base = resolve(ref) if ref else _identity()
        result = _matmul(base, node['matrix'])
        cache[name] = result
        return result

    return resolve


def _sensor_pose_matrix(link, sensor_name):
    if link is None:
        return _identity()
    for sensor in link.findall('sensor'):
        if sensor.get('name') == sensor_name:
            pose = sensor.find('pose')
            return _pose_to_matrix(pose.text if pose is not None else None)
    return _identity()


def _joint_spec(joint):
    pose = joint.find('pose')
    axis = joint.findtext('axis/xyz') or '0 0 1'
    return {
        'name': joint.get('name'),
        'parent': joint.findtext('parent'),
        'child': joint.findtext('child'),
        'pose': _pose_to_matrix(pose.text if pose is not None else None),
        'axis': [float(v) for v in axis.split()],
    }


def _configure_lidar_mount(robot, lidar_mount):
    lidar_link = robot.find("link[@name='front_mid360']")
    joint = None
    for candidate in robot.findall('joint'):
        if (candidate.get('name') == 'front_livox_joint'
                or candidate.findtext('child') == 'front_mid360'):
            joint = candidate
            break
    if lidar_link is None or joint is None:
        return
    joint_pose = joint.find('pose')
    if (lidar_mount == 'chassis' and joint.findtext('parent') == 'chassis'
            and joint_pose is not None
            and joint_pose.get('relative_to') == 'chassis'):
        # Preserve byte-identical default world output for already chassis-mounted
        # checked-in robots.
        return
    gimbal_link = 'gimbal_yaw' if robot.find("link[@name='gimbal_yaw']") \
        is not None else ('gimbal_big_yaw'
                          if robot.find("link[@name='gimbal_big_yaw']")
                          is not None else None)
    if lidar_mount == 'gimbal' and gimbal_link is None:
        raise ValueError('robot has no gimbal_yaw/gimbal_big_yaw link')
    resolve = _model_frames(robot)
    chassis_inv = _rigid_inverse(resolve('chassis'))
    base_from_lidar = _matmul(chassis_inv, resolve('front_mid360'))
    base_from_gimbal = (_matmul(chassis_inv, resolve(gimbal_link))
                        if gimbal_link is not None else _identity())
    parent = 'chassis' if lidar_mount == 'chassis' else gimbal_link
    target_from_lidar = base_from_lidar if lidar_mount == 'chassis' else \
        _matmul(_rigid_inverse(base_from_gimbal), base_from_lidar)
    joint.find('parent').text = parent
    pose = joint.find('pose')
    if pose is None:
        pose = ET.SubElement(joint, 'pose')
    pose.text = _matrix_to_pose_text(target_from_lidar)
    pose.set('relative_to', parent)
    # The lidar link itself stays rigidly attached at the joint origin.
    link_pose = lidar_link.find('pose')
    if link_pose is None:
        link_pose = ET.SubElement(lidar_link, 'pose')
    link_pose.text = '0 0 0 0 0 0'
    link_pose.set('relative_to', joint.get('name'))


def _vehicle_frames_yaml(robot, lidar_mount):
    resolve = _model_frames(robot)
    chassis_inv = _rigid_inverse(resolve('chassis'))

    def relative(name):
        if name is None or robot.find(f"link[@name='{name}']") is None:
            return _identity()
        return _matmul(chassis_inv, resolve(name))

    joint_by_name = {joint.get('name'): joint
                     for joint in robot.findall('joint')}

    def first_joint(names):
        for name in names:
            if name in joint_by_name:
                return joint_by_name[name]
        return None

    yaw_joint = first_joint(('gimbal_yaw_joint', 'gimbal_big_yaw_joint'))
    roll_joint = first_joint(('gimbal_roll_joint',))
    small_joint = first_joint(('gimbal_small_yaw_joint',))
    pitch_joint = first_joint(('gimbal_pitch_joint',))

    def empty_joint(axis):
        return {
            'parent_from_axis': _pose_yaml(_identity()),
            'rotor_from_child': _pose_yaml(_identity()),
        }

    axes = {}
    joints = {}
    for key, joint, default_axis, parent_fallback in (
            ('yaw_big', yaw_joint, [0, 0, 1], 'chassis'),
            ('roll', roll_joint, [1, 0, 0], 'gimbal_yaw'),
            ('yaw_small', small_joint, [0, 0, 1], 'gimbal_roll'),
            ('pitch', pitch_joint, [0, 1, 0], 'gimbal_small_yaw')):
        if joint is None:
            axes[key] = {'sign': 1, 'zero_rad': 0.0, 'axis': default_axis}
            joints[key] = empty_joint(default_axis)
            continue
        spec = _joint_spec(joint)
        parent_name = spec['parent'] or parent_fallback
        parent_matrix = relative(parent_name)
        joint_matrix = _matmul(chassis_inv, resolve(spec['name']))
        child_matrix = relative(spec['child'])
        axis = spec['axis']
        norm = math.sqrt(sum(v * v for v in axis))
        axis = [v / norm for v in axis]
        axes[key] = {'sign': 1, 'zero_rad': 0.0, 'axis': axis}
        joints[key] = {
            'parent_from_axis': _pose_yaml(
                _matmul(_rigid_inverse(parent_matrix), joint_matrix)),
            'rotor_from_child': _pose_yaml(
                _matmul(_rigid_inverse(joint_matrix), child_matrix)),
        }

    lidar_link = robot.find("link[@name='front_mid360']")
    imu_from_link = _sensor_pose_matrix(lidar_link, 'front_mid360_imu')
    if lidar_link is not None:
        base_from_lidar = relative('front_mid360')
        base_from_imu = _matmul(base_from_lidar, imu_from_link)
        imu_from_lidar = _rigid_inverse(imu_from_link)
    else:
        base_from_imu = _identity()
        imu_from_lidar = _identity()
    gimbal_link = 'gimbal_yaw' if robot.find("link[@name='gimbal_yaw']") \
        is not None else ('gimbal_big_yaw'
                          if robot.find("link[@name='gimbal_big_yaw']")
                          is not None else 'gimbal_big_yaw')
    gimbal_mount = (base_from_imu if gimbal_link == 'chassis' else
                    _matmul(_rigid_inverse(relative(gimbal_link)),
                            base_from_imu))
    mounts = {
        'chassis': {
            'parent': 'chassis',
            'xyz_m': _pose_yaml(base_from_imu)['position_m'],
            'wxyz': [_pose_yaml(base_from_imu)['orientation_xyzw'][3]]
                    + _pose_yaml(base_from_imu)['orientation_xyzw'][:3],
        },
        'gimbal': {
            'parent': gimbal_link,
            'xyz_m': _pose_yaml(gimbal_mount)['position_m'],
            'wxyz': [_pose_yaml(gimbal_mount)['orientation_xyzw'][3]]
                    + _pose_yaml(gimbal_mount)['orientation_xyzw'][:3],
        },
    }

    pitch_link = None
    if pitch_joint is not None:
        pitch_link = pitch_joint.findtext('child')
    camera_link_name = 'front_industrial_camera' \
        if robot.find("link[@name='front_industrial_camera']") is not None \
        else ('camera' if robot.find("link[@name='camera']") is not None
              else None)
    optical_link_name = 'front_industrial_camera_optical_frame' \
        if robot.find("link[@name='front_industrial_camera_optical_frame']") \
        is not None else None
    camera_link_name = camera_link_name or optical_link_name
    pitch_from_camera = (
        _matmul(_rigid_inverse(relative(pitch_link)),
                relative(camera_link_name))
        if pitch_link and camera_link_name else _identity())
    camera_from_optical = (
        _matmul(_rigid_inverse(relative(camera_link_name)),
                relative(optical_link_name))
        if camera_link_name and optical_link_name else _identity())
    chassis_link = robot.find("link[@name='chassis']")
    base_from_chassis_imu = _sensor_pose_matrix(chassis_link, 'chassis_imu')
    return {
        'version': 1,
        'monitor_only': False,
        'active_mount': lidar_mount,
        'history': {
            'duration_ms': 2000,
            'max_gap_ms': 20,
            'max_age_ms': 30,
            'max_wait_ms': 10,
        },
        'clock': {
            'rx_delay_ms': 0,
            'uncertainty_ms': 5,
            'calibrated': False,
        },
        'command': {
            'profile': 'si_cloud',
            'rotate_chassis_to_cloud': True,
            'linear_velocity_scale': 1.0,
            'yaw_rate_scale': 1.0,
            'vx_sign': 1,
            'vy_sign': 1,
            'wz_sign': 1,
            'max_angle_error_rad': 0.03,
        },
        'axes': axes,
        'joints': joints,
        'mounts': mounts,
        'extrinsics': {
            'imu_from_lidar': _pose_yaml(imu_from_lidar),
            'pitch_from_camera': _pose_yaml(pitch_from_camera),
            'camera_from_optical': _pose_yaml(camera_from_optical),
            'base_from_chassis_imu': _pose_yaml(base_from_chassis_imu),
        },
    }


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
            target_model=None, outpost_anchor=None, rune_anchor=None,
            lidar_mount=None):
    '''Generate a normalized world/config pair. Returns output YAML path.'''
    if team not in ('red', 'blue'):
        raise ValueError('team must be red or blue')
    if lidar_mount is None:
        lidar_mount = 'gimbal' if robot_name == 'lidar_bigyaw_robot' else 'chassis'
    if lidar_mount not in ('chassis', 'gimbal'):
        raise ValueError('lidar_mount must be chassis or gimbal')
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
    _configure_lidar_mount(robot, lidar_mount)
    remove_calibration_plate(robot)
    apply_team(robot, team, _role(robot_name), number=3, asset_root=ASSETS)
    validate_sticker_references(robot, ASSETS)
    world.append(robot)
    vehicle_frames_path = output.with_name('vehicle_frames.yaml')
    vehicle_frames_path.parent.mkdir(parents=True, exist_ok=True)
    vehicle_frames_path.write_text(
        '# Generated by prepareGuganavSimulation.py; SDF-consistent extrinsics.\n'
        + yaml.safe_dump(_vehicle_frames_yaml(robot, lidar_mount),
                         sort_keys=False, allow_unicode=True))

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
        if world_name == 'rmuc2027_official' and spec.adapter == 'official' \
                and outpost_anchor is None:
            extracted = extract_official_outposts(world)
            strip_official_static_targets(world, strip_outpost=True)
            for fit_team, fit in extracted.items():
                name = f'pn_outpost_{fit_team}'
                cx, cy, cz = fit['center']
                # Clean static pedestal from floor (0.34 m) up to 1.12 m,
                # keeping >= 17 cm vertical clearance under rotating armors.
                inject_static_pillar(
                    world, f'{name}_pedestal', cx, cy, 0.34, 1.12, radius=0.20)
                inject_outpost(
                    world, name, (cx, cy, cz, 0, 0, 0), team=fit_team,
                    height_offsets=fit['heights'], radius=fit['radius'],
                    initial_phase_rad=fit['phase0'])
                rotors.append(_make_rotor_config(
                    'outpost', name, constant_speed=OUTPOST_SPEED_RADPS,
                    direction=outpost_direction))
        elif world_name == 'rmuc_2026' and outpost_anchor is None:
            # Both red and blue outposts on the carved RMUC 2026 arena rotate
            # above their intact static pedestals (carved above z=1.63 m).
            uc_outposts = (
                ('red', (3.063, 3.876, 1.88, 0.0, 0.0, 0.0)),
                ('blue', (-3.063, -3.850, 1.88, 0.0, 0.0, 0.0)),
            )
            for fit_team, pose in uc_outposts:
                name = f'pn_outpost_{fit_team}'
                inject_outpost(world, name, pose, team=fit_team,
                               height_mode=outpost_height_mode)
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
        def _append_rune_rotor(model_name):
            if rune_mode == 'small':
                rotors.append(_make_rotor_config(
                    'rune_small', model_name,
                    constant_speed=RUNE_SMALL_SPEED_RADPS,
                    direction=rune_direction))
            elif rune_mode == 'large':
                rotors.append(_make_rotor_config(
                    'rune_large', model_name, direction=rune_direction,
                    amplitude=rune_amplitude, frequency=rune_frequency,
                    phase=rune_phase))
            else:
                raise ValueError('rune_mode must be small or large')

        if world_name in ('rmuc2027_official', 'rmuc_2026') \
                and rune_anchor is None:
            if world_name == 'rmuc2027_official':
                strip_official_static_targets(world, strip_rune=True)
                inject_static_pillar(
                    world, 'pn_rune_pylon', 0.0, 0.0, 0.20, 2.70, radius=0.11)
                uc_runes = (
                    ('red', (-0.25, 0.25, 2.60, 0.0, 0.0, 2.3561945)),
                    ('blue', (0.25, -0.25, 2.60, 0.0, 0.0, -0.7853982)),
                )
            else:
                inject_static_pillar(
                    world, 'pn_rune_pylon', 0.0, 0.0, 0.40, 3.05, radius=0.11)
                uc_runes = (
                    ('red', (0.25, -0.25, 3.00, 0.0, 0.0, -0.7853982)),
                    ('blue', (-0.25, 0.25, 3.00, 0.0, 0.0, 2.3561945)),
                )
            for r_team, pose in uc_runes:
                name = f'pn_rune_{r_team}'
                inject_rune(world, name, pose, team=r_team,
                            blade_states=rune_blade_states)
                _append_rune_rotor(name)
        else:
            pose = list(rune_anchor) if rune_anchor is not None else \
                _anchor(world_name, team, 'rune')
            name = 'pn_rune'
            inject_rune(world, name, pose, team=rune_team_value,
                        blade_states=rune_blade_states)
            _append_rune_rotor(name)

    world_path = output.with_suffix('.sdf')
    root = ET.Element('sdf', version='1.7')
    root.append(world)
    save_xml(root, world_path)
    config = dict(version=1, backend='gazebosim', world=world_path.name,
                  model=spawn['name'], step_size_s=.001,
                  base_height_m=float(
                      robot.find("link[@name='chassis']/pose").text.split()[2]),
                  chassis_link='chassis', render_sensors=render_sensors,
                  lidar_mount=lidar_mount,
                  vehicle_frames=vehicle_frames_path.name)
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
                        default='lidar_chassis_robot')
    parser.add_argument('--target-robot-model', choices=ROBOT_NAMES)
    parser.add_argument('--team', choices=('red', 'blue'), default='red')
    parser.add_argument('--output', type=Path,
                        default=ROOT / 'run/guganav/simulation.yaml')
    parser.add_argument('--expand-robots', action='store_true')
    parser.add_argument('--render-sensors', action='store_true')
    parser.add_argument('--lidar-mount', choices=('chassis', 'gimbal'),
                        default=None)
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
        target_model=args.target_robot_model,
        lidar_mount=args.lidar_mount))


if __name__ == '__main__':
    main()
