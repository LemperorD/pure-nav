#!/usr/bin/env python3
"""SDF builders for physically jointed rotating outpost and rune targets.

Both models use a fixed stator, a revolute ``spin_joint`` and a dynamic rotor
with positive-definite inertia and collision geometry.  Materials are emitted
per team so red and blue instances may coexist in one world.
"""
from __future__ import annotations

import math
from pathlib import Path
import xml.etree.ElementTree as ET

from armor_materials import TEAM_MATERIALS, DARK_ARMOR_MATERIAL

ROOT = Path(__file__).resolve().parents[2]
ASSETS = ROOT / 'assets/simulation'
MODELS = ASSETS / 'models'

OUTPOST_RADIUS_M = 0.276
OUTPOST_SPEED_RADPS = 0.8 * math.pi  # 0.4 r/s
RUNE_SMALL_SPEED_RADPS = math.pi / 3.0
RUNE_BLADE_RADIUS_M = 0.7
RUNE_BLADE_HALF_WIDTH_M = 0.15
RUNE_BLADE_HALF_HEIGHT_M = 0.15


def _child(parent: ET.Element, tag: str, text: str | None = None, **attrs):
    item = ET.SubElement(parent, tag, **{k: str(v) for k, v in attrs.items()})
    if text is not None:
        item.text = str(text)
    return item


def _pose(parent: ET.Element, values, relative_to: str | None = None):
    attrs = {}
    if relative_to is not None:
        attrs['relative_to'] = relative_to
    return _child(parent, 'pose',
                  ' '.join(f'{float(v):.9g}' for v in values), **attrs)


def _material(parent: ET.Element, values: dict[str, str]):
    material = ET.SubElement(parent, 'material')
    for key in ('ambient', 'diffuse', 'specular', 'emissive'):
        if key in values:
            ET.SubElement(material, key).text = values[key]
    return material


def _inertial(link: ET.Element, mass: float, ix: float, iy: float, iz: float,
              pose=(0, 0, 0, 0, 0, 0)):
    inertial = ET.SubElement(link, 'inertial')
    _pose(inertial, pose)
    _child(inertial, 'mass', str(mass))
    inertia = ET.SubElement(inertial, 'inertia')
    _child(inertia, 'ixx', str(ix))
    _child(inertia, 'ixy', '0')
    _child(inertia, 'ixz', '0')
    _child(inertia, 'iyy', str(iy))
    _child(inertia, 'iyz', '0')
    _child(inertia, 'izz', str(iz))


def _box_visual(link: ET.Element, name: str, pose, size,
                material: dict[str, str]):
    visual = ET.SubElement(link, 'visual', name=name)
    _pose(visual, pose)
    geometry = ET.SubElement(visual, 'geometry')
    box = ET.SubElement(geometry, 'box')
    _child(box, 'size', ' '.join(f'{float(v):.9g}' for v in size))
    _material(visual, material)
    return visual


def _cylinder_visual(link: ET.Element, name: str, pose, radius: float,
                     length: float, material: dict[str, str]):
    visual = ET.SubElement(link, 'visual', name=name)
    _pose(visual, pose)
    geometry = ET.SubElement(visual, 'geometry')
    cylinder = ET.SubElement(geometry, 'cylinder')
    _child(cylinder, 'radius', str(radius))
    _child(cylinder, 'length', str(length))
    _material(visual, material)
    return visual


def _mesh_visual(link: ET.Element, name: str, pose, uri: str, scale,
                 material: dict[str, str]):
    visual = ET.SubElement(link, 'visual', name=name)
    _pose(visual, pose)
    geometry = ET.SubElement(visual, 'geometry')
    mesh = ET.SubElement(geometry, 'mesh')
    _child(mesh, 'uri', uri)
    _child(mesh, 'scale', ' '.join(f'{float(v):.6g}' for v in scale))
    _material(visual, material)
    return visual


def _box_collision(link: ET.Element, name: str, pose, size):
    collision = ET.SubElement(link, 'collision', name=name)
    _pose(collision, pose)
    geometry = ET.SubElement(collision, 'geometry')
    box = ET.SubElement(geometry, 'box')
    _child(box, 'size', ' '.join(f'{float(v):.9g}' for v in size))


def _cylinder_collision(link: ET.Element, name: str, pose, radius: float,
                        length: float):
    collision = ET.SubElement(link, 'collision', name=name)
    _pose(collision, pose)
    geometry = ET.SubElement(collision, 'geometry')
    cylinder = ET.SubElement(geometry, 'cylinder')
    _child(cylinder, 'radius', str(radius))
    _child(cylinder, 'length', str(length))


def _sticker_visual(link: ET.Element, name: str, texture: str, pose,
                    size=(0.130, 0.120)):
    visual = ET.SubElement(link, 'visual', name=name)
    _pose(visual, pose)
    geometry = ET.SubElement(visual, 'geometry')
    plane = ET.SubElement(geometry, 'plane')
    _child(plane, 'normal', '0 0 1')
    _child(plane, 'size', f'{size[0]} {size[1]}')
    material = ET.SubElement(visual, 'material')
    _child(material, 'ambient', '0.75 0.75 0.75 1')
    _child(material, 'diffuse', '0.9 0.9 0.9 1')
    _child(material, 'specular', '0.08 0.08 0.08 1')
    pbr = ET.SubElement(material, 'pbr')
    metal = ET.SubElement(pbr, 'metal')
    _child(metal, 'albedo_map', texture)
    _child(metal, 'metalness', '0')
    _child(metal, 'roughness', '1')
    return visual


def _textured_ring_visual(link: ET.Element, name: str, pose, texture: str,
                          size: float = 0.330):
    visual = ET.SubElement(link, 'visual', name=name)
    _pose(visual, pose)
    geometry = ET.SubElement(visual, 'geometry')
    plane = ET.SubElement(geometry, 'plane')
    _child(plane, 'normal', '0 0 1')
    _child(plane, 'size', f'{size} {size}')
    material = ET.SubElement(visual, 'material')
    _child(material, 'ambient', '1.0 1.0 1.0 1')
    _child(material, 'diffuse', '1.0 1.0 1.0 1')
    _child(material, 'specular', '0.05 0.05 0.05 1')
    _child(material, 'emissive', '1.0 1.0 1.0 1')
    pbr = ET.SubElement(material, 'pbr')
    metal = ET.SubElement(pbr, 'metal')
    _child(metal, 'albedo_map', texture)
    _child(metal, 'emissive_map', texture)
    _child(metal, 'metalness', '0')
    _child(metal, 'roughness', '1')
    return visual


def build_outpost_model(team: str = 'blue', name: str = 'pn_outpost',
                        radius: float = OUTPOST_RADIUS_M,
                        height_offsets=(0.0, 0.0, 0.0),
                        initial_phase_rad: float = 0.0,
                        joint_name: str = 'spin_joint',
                        official_armors=None,
                        mjarena_rotor: dict | None = None) -> ET.Element:
    """Create a rotating three-armor outpost with equal/tiered heights."""
    team = str(team).lower()
    if team not in TEAM_MATERIALS:
        raise ValueError(f'unsupported outpost team: {team}')
    if len(height_offsets) != 3:
        raise ValueError('outpost requires three height offsets')
    light = TEAM_MATERIALS[team]
    dark = DARK_ARMOR_MATERIAL

    root = ET.Element('sdf', version='1.7')
    model = ET.SubElement(root, 'model', name=name)
    _child(model, 'static', 'false')
    _pose(model, (0, 0, 0, 0, 0, 0))

    stator = ET.SubElement(model, 'link', name='stator')
    _pose(stator, (0, 0, 0, 0, 0, 0))
    _inertial(stator, 8.0, 0.5, 0.5, 0.2, pose=(0, 0, -0.5, 0, 0, 0))
    if mjarena_rotor is None:
        _cylinder_collision(stator, 'support_collision', (0, 0, -0.5, 0, 0, 0),
                            0.09, 1.0)
        _cylinder_visual(stator, 'support_visual', (0, 0, -0.5, 0, 0, 0),
                         0.09, 1.0, {
                             'ambient': '0.12 0.12 0.14 1',
                             'diffuse': '0.18 0.18 0.20 1',
                             'specular': '0.25 0.25 0.25 1'})

    anchor = ET.SubElement(model, 'joint', name='anchor_joint', type='fixed')
    _child(anchor, 'parent', 'world')
    _child(anchor, 'child', 'stator')

    rotor = ET.SubElement(model, 'link', name='rotor')
    _pose(rotor, (0, 0, 0, 0, 0, 0), relative_to=joint_name)
    _inertial(rotor, 2.5, 0.08, 0.08, 0.10)
    _cylinder_collision(rotor, 'rotor_collision', (0, 0, 0, 0, 0, 0),
                        0.06, 0.08)
    if mjarena_rotor is not None:
        for vis in mjarena_rotor.get('visuals', []):
            r, g, b, a = vis['rgba']
            mat = {
                'ambient': f'{r * 0.55:.4f} {g * 0.55:.4f} {b * 0.55:.4f} {a:.3f}',
                'diffuse': f'{r:.4f} {g:.4f} {b:.4f} {a:.3f}',
                'specular': '0.18 0.18 0.18 1',
            }
            if (r > 0.85 and g < 0.15 and b < 0.15) or (b > 0.85 and r < 0.15 and g < 0.15):
                mat['emissive'] = f'{r * 0.75:.4f} {g * 0.75:.4f} {b * 0.75:.4f} 1'
            _mesh_visual(rotor, vis['name'], (0, 0, 0, 0, 0, 0),
                         vis['uri'], (1, 1, 1), mat)
    else:
        _cylinder_visual(rotor, 'upper_platform', (0, 0, 0, 0, 0, 0),
                         0.06, 0.05, dark)
        # A small central hub visual makes rotation visibly obvious.
        _cylinder_visual(rotor, 'hub_light', (0, 0, 0.03, 0, 0, 0),
                         0.035, 0.012, light)

    spin = ET.SubElement(model, 'joint', name=joint_name, type='revolute')
    _pose(spin, (0, 0, 0, 0, 0, 0), relative_to='stator')
    _child(spin, 'parent', 'stator')
    _child(spin, 'child', 'rotor')
    axis = ET.SubElement(spin, 'axis')
    _child(axis, 'xyz', '0 0 1')
    limit = ET.SubElement(axis, 'limit')
    _child(limit, 'lower', '-1e16')
    _child(limit, 'upper', '1e16')
    _child(limit, 'velocity', '8')
    _child(limit, 'effort', '100')
    dynamics = ET.SubElement(axis, 'dynamics')
    _child(dynamics, 'damping', '0.02')

    for i in range(3):
        angle = initial_phase_rad + 2.0 * math.pi * i / 3.0
        height = float(height_offsets[i])
        x = radius * math.cos(angle)
        y = radius * math.sin(angle)
        if official_armors is not None:
            # 官方装甲坐标系在板中心，保留各板的俯仰和横滚。
            local_pose, source = official_armors[i]
            x, y, height = local_pose[:3]
            angle = math.atan2(y, x)
        elif mjarena_rotor is not None:
            local_pose = mjarena_rotor['armor_poses'][i]
            x, y, height = local_pose[:3]
            angle = math.atan2(y, x)
        # Connect the three tiers to the rotating hub, including the vertical
        # offset of each target. A bare fixed joint has no rendered geometry.
        if mjarena_rotor is None:
            span = math.hypot(radius, height)
            _box_visual(rotor, f'arm_{i}',
                        (x / 2, y / 2, height / 2, 0,
                         -math.atan2(height, radius), angle),
                        (span, 0.038, 0.035), dark)
        joint = ET.SubElement(model, 'joint',
                              name=f'armor_{i}_joint', type='fixed')
        joint_pose = (x, y, height - 0.0625, 0, 0, angle)
        link_z = 0.0
        if official_armors is not None or mjarena_rotor is not None:
            # 评分器按装甲下边缘向上 62.5 mm 计算中心，偏移沿板的局部 Z。
            joint_pose = local_pose
            link_z = -0.0625
        _pose(joint, joint_pose, relative_to='rotor')
        _child(joint, 'parent', 'rotor')
        _child(joint, 'child', f'armor_{i}')
        armor = ET.SubElement(model, 'link', name=f'armor_{i}')
        _pose(armor, (0, 0, link_z, 0, 0, 0), relative_to=f'armor_{i}_joint')
        _inertial(armor, 0.1, 0.0003065, 0.0001422, 0.0001670,
                  pose=(0, 0, 0.0625, 0, 0, 0))
        if mjarena_rotor is not None:
            # 真实 CAD 视觉由 rotor 网格承载，此处补充薄碰撞体与官方前哨站贴纸。
            _box_collision(armor, 'collision', (-0.0065, 0, 0.0625, 0, 0, 0),
                           (0.013, 0.1408, 0.125))
            _sticker_visual(
                armor, 'sticker_visual',
                'model://rm21_armor_module/materials/textures/small_outpost.png',
                (0.004, 0, 0.0625, math.pi / 2.0, 0, math.pi / 2.0))
            continue
        if official_armors is not None:
            # 原 CAD 的背板与支架是同一网格。重建背板，原灯条和贴纸随关节运动。
            backing = (-0.0065, 0, 0.0625, 0, 0, 0)
            size = (0.013, 0.1408, 0.125)
            _box_visual(armor, 'backing', backing, size, dark)
            _box_collision(armor, 'collision', backing, size)
            for visual in source.findall('visual'):
                pose = visual.find('pose')
                values = [float(v) for v in pose.text.split()]
                values[2] -= link_z
                pose.text = ' '.join(map(str, values))
                armor.append(visual)
            continue
        for visual_name, uri in (
                ('visual', 'model://rm21_armor_module/meshes/small_armor.dae'),
                ('target_visual',
                 'model://rm21_armor_module/meshes/small_armor_target.dae')):
            visual = ET.SubElement(armor, 'visual', name=visual_name)
            geometry = ET.SubElement(visual, 'geometry')
            mesh = ET.SubElement(geometry, 'mesh')
            _child(mesh, 'uri', uri)
            _material(visual, dark)
        light_visual = ET.SubElement(armor, 'visual',
                                     name='light_bar_visual')
        geometry = ET.SubElement(light_visual, 'geometry')
        mesh = ET.SubElement(geometry, 'mesh')
        _child(mesh, 'uri',
               'model://rm21_armor_module/meshes/small_armor_light_bar.dae')
        _material(light_visual, light)
        _sticker_visual(
            armor, 'sticker_visual',
            'model://rm21_armor_module/materials/textures/small_outpost.png',
            (0.014, 0, 0.0625, math.pi / 2.0, 0, math.pi / 2.0))
        _box_collision(armor, 'collision', (0, 0, 0.0625, 0, 0, 0),
                       (0.013, 0.135, 0.125))
    return root


def _blade_material(team: str, state: str) -> dict[str, str]:
    # Real energy-rune targets are bright orange-red concentric rings; active
    # blades are highlighted, idle blades stay dark and hit blades stay steady.
    light = dict(TEAM_MATERIALS[team])
    if state == 'active':
        return {
            'ambient': '0.85 0.12 0.04 1',
            'diffuse': '1.0 0.22 0.06 1',
            'emissive': '1.0 0.16 0.04 1',
            'specular': '0.2 0.1 0.05 1',
        }
    if state == 'hit':
        return {
            'ambient': light['ambient'],
            'diffuse': light['diffuse'],
            'emissive': light['emissive'],
            'specular': light['specular'],
        }
    return {
        'ambient': '0.10 0.02 0.01 1',
        'diffuse': '0.18 0.03 0.02 1',
        'emissive': '0.20 0.03 0.01 1',
        'specular': '0.03 0.01 0.01 1',
    }


def build_rune_model(team: str = 'blue', name: str = 'pn_rune',
                     joint_name: str = 'spin_joint',
                     blade_states=None) -> ET.Element:
    """Create a rotating five-blade rune around the horizontal local X axis."""
    team = str(team).lower()
    if team not in TEAM_MATERIALS:
        raise ValueError(f'unsupported rune team: {team}')
    states = list(blade_states) if blade_states is not None else \
        ['active', 'idle', 'idle', 'idle', 'idle']
    if len(states) != 5 or any(s not in ('idle', 'active', 'hit')
                               for s in states):
        raise ValueError('rune requires five idle/active/hit blade states')
    dark = DARK_ARMOR_MATERIAL

    root = ET.Element('sdf', version='1.7')
    model = ET.SubElement(root, 'model', name=name)
    _child(model, 'static', 'false')
    _pose(model, (0, 0, 0, 0, 0, 0))

    stator = ET.SubElement(model, 'link', name='stator')
    _pose(stator, (0, 0, 0, 0, 0, 0))
    _inertial(stator, 12.0, 0.6, 0.6, 0.4, pose=(0, 0, -0.8, 0, 0, 0))
    _cylinder_collision(stator, 'support_collision',
                        (-0.20, 0, -0.8, 0, 0, 0), 0.06, 1.6)
    _cylinder_collision(stator, 'hub_collision',
                        (-0.16, 0, 0, 0, math.pi / 2, 0), 0.09, 0.08)
    _cylinder_visual(stator, 'support_visual',
                     (-0.20, 0, -0.8, 0, 0, 0), 0.06, 1.6, {
                         'ambient': '0.12 0.12 0.14 1',
                         'diffuse': '0.18 0.18 0.20 1',
                         'specular': '0.25 0.25 0.25 1'})
    _cylinder_visual(stator, 'hub_visual',
                     (-0.16, 0, 0, 0, math.pi / 2, 0), 0.10, 0.08, dark)

    anchor = ET.SubElement(model, 'joint', name='anchor_joint', type='fixed')
    _child(anchor, 'parent', 'world')
    _child(anchor, 'child', 'stator')

    rotor = ET.SubElement(model, 'link', name='rotor')
    _pose(rotor, (0, 0, 0, 0, 0, 0), relative_to=joint_name)
    _inertial(rotor, 1.5, 0.50, 0.25, 0.25)
    _cylinder_collision(rotor, 'rotor_collision',
                        (0, 0, 0, 0, math.pi / 2, 0), 0.06, 0.10)
    _cylinder_visual(rotor, 'rotor_hub', (-0.03, 0, 0, 0, math.pi / 2, 0),
                     0.085, 0.06, dark)

    spin = ET.SubElement(model, 'joint', name=joint_name, type='revolute')
    _pose(spin, (0, 0, 0, 0, 0, 0), relative_to='stator')
    _child(spin, 'parent', 'stator')
    _child(spin, 'child', 'rotor')
    axis = ET.SubElement(spin, 'axis')
    _child(axis, 'xyz', '1 0 0')
    limit = ET.SubElement(axis, 'limit')
    _child(limit, 'lower', '-1e16')
    _child(limit, 'upper', '1e16')
    _child(limit, 'velocity', '10')
    _child(limit, 'effort', '100')
    dynamics = ET.SubElement(axis, 'dynamics')
    _child(dynamics, 'damping', '0.02')

    # Central high-contrast emissive 3D "R" mark facing +X (real rune has a
    # small red glowing R instead of a large bright disc).
    r_material = {
        'ambient': '0.55 0.05 0.02 1',
        'diffuse': '1.0 0.12 0.04 1',
        'emissive': '1.0 0.10 0.03 1',
        'specular': '0.15 0.05 0.02 1',
    }
    r_bars = (
        ('stem', -0.045, 0.0, 0.025, 0.18, 0.0),
        ('top', -0.005, 0.075, 0.095, 0.025, 0.0),
        ('middle', -0.005, 0.005, 0.095, 0.025, 0.0),
        ('bowl', 0.040, 0.045, 0.025, 0.085, 0.0),
        ('leg', 0.038, -0.055, 0.028, 0.130, -0.32),
    )
    # The central R logo is physically mounted on the fixed stator behind the
    # rotating blades (real rune R stays upright while the blade wheel spins).
    for name, y_center, z_center, width_y, height_z, roll in r_bars:
        _box_visual(stator, f'center_r_{name}',
                    (0.045, y_center, z_center, roll, 0, 0),
                    (0.012, width_y, height_z), r_material)

    for i in range(5):
        beta = 2.0 * math.pi * i / 5.0
        y = RUNE_BLADE_RADIUS_M * math.cos(beta)
        z = RUNE_BLADE_RADIUS_M * math.sin(beta)
        joint = ET.SubElement(model, 'joint',
                              name=f'blade_{i}_joint', type='fixed')
        _pose(joint, (0, y, z, beta - math.pi / 2.0, 0, 0),
              relative_to='rotor')
        _child(joint, 'parent', 'rotor')
        _child(joint, 'child', f'blade_{i}')
        blade = ET.SubElement(model, 'link', name=f'blade_{i}')
        _pose(blade, (0, 0, 0, 0, 0, 0), relative_to=f'blade_{i}_joint')
        _inertial(blade, 0.08, 0.0010, 0.0010, 0.0010)
        state = states[i]
        ring = _blade_material(team, state)
        # Dark circular backing plate plus an anti-aliased concentric target
        # texture (smooth circular rings stay recognisable at every rotor
        # angle instead of polygon aliasing).
        _cylinder_visual(blade, f'blade_{i}_backing',
                         (0, 0, 0, 0, math.pi / 2, 0), 0.175, 0.020, dark)
        texture_name = {
            'active': 'target_active.png',
            'idle': 'target_idle.png',
            'hit': 'target_hit.png',
        }[state]
        _textured_ring_visual(
            blade, f'blade_{i}_ring_{state}',
            (0.022, 0, 0, 0, math.pi / 2, 0),
            f'model://pn_rune/materials/textures/{texture_name}')
        # Segmented orange LED bead row along the radial spoke (mirrors the
        # real energy rune's glowing spoke strip).
        spoke_material = {
            'ambient': '0.8 0.35 0.04 1',
            'diffuse': '1.0 0.55 0.08 1',
            'emissive': '1.0 0.48 0.06 1',
            'specular': '0.1 0.05 0.02 1',
        } if state != 'idle' else {
            'ambient': '0.25 0.10 0.02 1',
            'diffuse': '0.4 0.16 0.03 1',
            'emissive': '0.45 0.18 0.02 1',
            'specular': '0.03 0.02 0.01 1',
        }
        # A structural spar behind each LED strip rotates with the blade.
        _box_visual(blade, f'blade_{i}_spar', (-0.016, 0, -0.36, 0, 0, 0),
                    (0.024, 0.055, 0.63), dark)
        for bead in range(7):
            z_pos = -0.52 + bead * 0.055
            _box_visual(blade, f'blade_{i}_spoke_{state}_{bead}',
                        (0.022, 0, z_pos, 0, 0, 0),
                        (0.020, 0.030, 0.032), spoke_material)
    return root


def outpost_height_offsets(mode: str):
    if mode == 'equal':
        return (0.0, 0.0, 0.0)
    if mode == 'tiered':
        return (-0.10, 0.0, 0.10)
    raise ValueError(f'unsupported outpost height mode: {mode}')


def _write_config(directory: Path, name: str, description: str) -> None:
    root = ET.Element('model')
    _child(root, 'name', name)
    _child(root, 'version', '1.0')
    _child(root, 'sdf', 'model.sdf', version='1.7')
    _child(root, 'description', description)
    ET.indent(root, space='  ')
    ET.ElementTree(root).write(directory / 'model.config',
                               encoding='utf-8', xml_declaration=True)


def write_rune_ring_mesh(assets: Path = ASSETS) -> None:
    """Write a unit annular ring STL used by rune target visuals."""
    import struct
    directory = Path(assets) / 'models' / 'pn_rune' / 'meshes'
    directory.mkdir(parents=True, exist_ok=True)
    segments = 64
    inner_radius = 0.82
    x0, x1 = -0.5, 0.5
    faces = []

    def quad(a, b, c, d):
        faces.append((a, b, c))
        faces.append((a, c, d))

    for i in range(segments):
        a0 = 2.0 * math.pi * i / segments
        a1 = 2.0 * math.pi * (i + 1) / segments
        c0, s0 = math.cos(a0), math.sin(a0)
        c1, s1 = math.cos(a1), math.sin(a1)
        quad((x0, c1, s1), (x1, c1, s1), (x1, c0, s0), (x0, c0, s0))
        quad((x0, inner_radius * c0, inner_radius * s0),
             (x1, inner_radius * c0, inner_radius * s0),
             (x1, inner_radius * c1, inner_radius * s1),
             (x0, inner_radius * c1, inner_radius * s1))
        quad((x1, inner_radius * c0, inner_radius * s0),
             (x1, c0, s0), (x1, c1, s1),
             (x1, inner_radius * c1, inner_radius * s1))
        quad((x0, inner_radius * c1, inner_radius * s1),
             (x0, c1, s1), (x0, c0, s0),
             (x0, inner_radius * c0, inner_radius * s0))
    out = bytearray(b'pn_rune target ring'.ljust(80, b'\0'))
    out += struct.pack('<I', len(faces))
    for a, b, c in faces:
        u = [b[i] - a[i] for i in range(3)]
        v = [c[i] - a[i] for i in range(3)]
        normal = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2],
                  u[0] * v[1] - u[1] * v[0]]
        length = math.sqrt(sum(value * value for value in normal)) or 1.0
        out += struct.pack('<3f', *(value / length for value in normal))
        for point in (a, b, c):
            out += struct.pack('<3f', *point)
        out += struct.pack('<H', 0)
    (directory / 'target_ring.stl').write_bytes(out)


def write_model_files(assets: Path = ASSETS) -> None:
    """Write static checked-in pn_outpost and pn_rune model definitions."""
    models = Path(assets) / 'models'
    write_rune_ring_mesh(assets)
    for name, builder, description in (
        ('pn_outpost',
         lambda: build_outpost_model('blue', 'pn_outpost', height_offsets=(0, 0, 0)),
         'Rotating three-armor outpost (stator, revolute spin_joint, rotor)'),
        ('pn_rune',
         lambda: build_rune_model('blue', 'pn_rune'),
         'Rotating five-blade energy rune (horizontal X spin_joint)'),
    ):
        directory = models / name
        directory.mkdir(parents=True, exist_ok=True)
        root = builder()
        ET.indent(root, space='  ')
        ET.ElementTree(root).write(directory / 'model.sdf',
                                   encoding='utf-8', xml_declaration=True)
        _write_config(directory, name, description)


def inject_outpost(world: ET.Element, name: str, pose, team: str = 'blue',
                   height_mode: str = 'tiered',
                   height_offsets=None, radius: float = OUTPOST_RADIUS_M,
                   initial_phase_rad: float = 0.0,
                   official_armors=None,
                   mjarena_rotor: dict | None = None) -> ET.Element:
    if height_offsets is None:
        height_offsets = outpost_height_offsets(height_mode)
    model = build_outpost_model(
        team=team, name=name, radius=radius,
        height_offsets=height_offsets,
        initial_phase_rad=initial_phase_rad,
        official_armors=official_armors,
        mjarena_rotor=mjarena_rotor).find('model')
    model.find('pose').text = ' '.join(f'{float(v):.9g}' for v in pose)
    world.append(model)
    return model


def inject_rune(world: ET.Element, name: str, pose, team: str = 'blue',
                blade_states=None, shared_pylon=False) -> ET.Element:
    model = build_rune_model(team=team, name=name,
                             blade_states=blade_states).find('model')
    model.find('pose').text = ' '.join(f'{float(v):.9g}' for v in pose)
    if shared_pylon:
        # 两面安装在同一根立柱上，用水平轴连接轮毂，避免出现悬空的独立支架。
        stator = model.find("link[@name='stator']")
        length = math.hypot(pose[0], pose[1])
        for tag in ('visual', 'collision'):
            support = stator.find(f"{tag}[@name='support_{tag}']")
            support.find('pose').text = f'{-length/2} 0 0 0 {math.pi/2} 0'
            support.find('geometry/cylinder/length').text = str(length)
        for i in range(5):
            blade = model.find(f"link[@name='blade_{i}']")
            _cylinder_collision(blade, 'backing_collision',
                                (0, 0, 0, 0, math.pi / 2, 0), 0.175, 0.020)
    world.append(model)
    return model


def _fit_circle(points):
    """Algebraic least-squares circle fit; returns (cx, cy, radius)."""
    if len(points) < 3:
        raise ValueError('circle fit requires at least three points')
    # Translate to first point for numerical stability.
    x0, y0 = points[0][0], points[0][1]
    rows = []
    rhs = []
    for x, y in points:
        dx, dy = x - x0, y - y0
        rows.append([2 * dx, 2 * dy])
        rhs.append(dx * dx + dy * dy)
    import numpy as np
    solution, *_ = np.linalg.lstsq(np.array(rows, dtype=float),
                                   np.array(rhs, dtype=float), rcond=None)
    cx = x0 + solution[0]
    cy = y0 + solution[1]
    radius = float(np.mean([math.hypot(x - cx, y - cy)
                            for x, y in points]))
    return cx, cy, radius


def extract_official_outposts(world: ET.Element):
    """Extract the six static official outpost armor models before removal.

    Returns a dict team -> fitted geometry; removes the six models from
    *world* while leaving base-armor models untouched.
    """
    result = {}
    remove = []
    for team in ('red', 'blue'):
        plates = []
        for index in range(3):
            name = f'{team}_outpost_armor_{index}_model'
            model = world.find(f"model[@name='{name}']")
            if model is None or not model.findtext('link/pose'):
                raise ValueError(f'missing official outpost armor pose: {name}')
            link = model.find('link')
            pose = [float(v) for v in link.findtext('pose').split()]
            plates.append((pose, link))
            remove.append(model)
        cx, cy, radius = _fit_circle([pose[:2] for pose, _ in plates])
        cz = sum(pose[2] for pose, _ in plates) / len(plates)
        # 零相位转子坐标轴与世界系平行，平移到各自的转轴即可。
        for pose, _ in plates:
            pose[0] -= cx
            pose[1] -= cy
            pose[2] -= cz
        result[team] = dict(center=(cx, cy, cz), radius=radius, armors=plates)
    for model in remove:
        world.remove(model)
    return result


OFFICIAL_STATIC_OUTPOST_LINKS = frozenset({'cad_13', 'cad_14', 'cad_15', 'cad_16'})
OFFICIAL_STATIC_RUNE_LINKS = frozenset({'cad_2', 'cad_3'})


def strip_official_static_targets(world: ET.Element, *,
                                  strip_outpost: bool = False,
                                  strip_rune: bool = False) -> list[str]:
    """Remove frozen static outpost/rune CAD links from rmuc2027_official."""
    targets = set()
    if strip_outpost:
        targets |= OFFICIAL_STATIC_OUTPOST_LINKS
    if strip_rune:
        targets |= OFFICIAL_STATIC_RUNE_LINKS
    if not targets:
        return []
    removed = []
    for model in world.findall('model'):
        if model.get('name') != 'rmuc2027_official':
            continue
        for link in list(model.findall('link')):
            name = link.get('name', '')
            if name in targets:
                model.remove(link)
                removed.append(name)
    if set(removed) != targets:
        raise ValueError(f'missing official target links: {sorted(targets - set(removed))}')
    return removed


def inject_static_pillar(world: ET.Element, name: str, x: float, y: float,
                         z_bottom: float, z_top: float,
                         radius: float = 0.14) -> ET.Element:
    """Add a clean static support column beneath rotating UC mechanisms."""
    length = max(0.05, float(z_top) - float(z_bottom))
    zc = 0.5 * (float(z_bottom) + float(z_top))
    model = ET.SubElement(world, 'model', name=name)
    _child(model, 'static', 'true')
    _pose(model, (x, y, zc, 0, 0, 0))
    link = ET.SubElement(model, 'link', name='pillar')
    _cylinder_collision(link, 'collision', (0, 0, 0, 0, 0, 0), radius, length)
    _cylinder_visual(link, 'visual', (0, 0, 0, 0, 0, 0), radius, length, {
        'ambient': '0.16 0.17 0.20 1',
        'diffuse': '0.24 0.26 0.30 1',
        'specular': '0.20 0.20 0.22 1',
    })
    return model


if __name__ == '__main__':
    write_model_files()
    print('Wrote pn_outpost and pn_rune model definitions')
