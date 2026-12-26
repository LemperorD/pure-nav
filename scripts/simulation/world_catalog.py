#!/usr/bin/env python3
"""Unified registry and loader for all simulation world entry points.

The repository has thirteen physical world files (``*.sdf`` / ``*.world``
containing ``<world>``).  This module discovers exactly those files, expands
nested ``<include>`` resources recursively with cycle/duplicate detection and
normalizes them for the native Gazebo Sim backend.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import copy
import xml.etree.ElementTree as ET

from prepareGuganavVisuals import visual_uri

ROOT = Path(__file__).resolve().parents[2]
ASSETS = ROOT / 'assets/simulation'
WORLDS = ASSETS / 'worlds'
MODELS = ASSETS / 'models'


@dataclass(frozen=True)
class WorldSpec:
    name: str
    source: Path
    adapter: str
    spawn_key: str
    anchor_key: str
    replace_models: tuple[str, ...] = ()


_SPECS = {
    'empty': ('empty_world.sdf', 'native', ()),
    'room_207': ('room_207_world.sdf', 'native', ()),
    'rmul_2024': ('rmul_2024_world.sdf', 'native', ()),
    'rmul_2025': ('rmul_2025_world.sdf', 'native', ()),
    'rmul_2026': ('rmul_2026_world.sdf', 'native', ()),
    'rmul_2027': ('rmul_2027_world.sdf', 'native', ()),
    'rmuc_2024': ('rmuc_2024_world.sdf', 'native', ()),
    'rmuc_2025': ('rmuc_2025_world.sdf', 'native', ()),
    'rmuc_2026': ('rmuc_2026_world.sdf', 'native', ()),
    'rmuc2027_official': (
        'rmuc2027_official.sdf', 'official',
        tuple(f'{team}_outpost_armor_{i}_model'
              for team in ('red', 'blue') for i in range(3))),
    'rmul_2026_embedded': ('rmul_2026.sdf', 'embedded', ()),
    'default': ('default.world', 'legacy', ()),
    'ignition': ('ignition.sdf', 'legacy', ()),
}


def discover_worlds(root: Path | str | None = None) -> dict[str, WorldSpec]:
    """Return all registered world specs; reject unregistered world files."""
    base = Path(root) if root is not None else ROOT
    if not (base / 'worlds').is_dir() and (base / 'assets/simulation/worlds').is_dir():
        base = base / 'assets/simulation'
    worlds_dir = base / 'worlds'
    if not worlds_dir.is_dir():
        # Also accept passing the worlds directory itself.
        if base.is_dir() and base.name == 'worlds':
            worlds_dir = base
            base = worlds_dir.parents[1] / 'assets/simulation'
        else:
            raise FileNotFoundError(f'world directory not found: {worlds_dir}')
    specs: dict[str, WorldSpec] = {}
    for name, (filename, adapter, replace) in _SPECS.items():
        source = worlds_dir / filename
        if not source.is_file():
            raise FileNotFoundError(source)
        specs[name] = WorldSpec(
            name=name, source=source, adapter=adapter,
            spawn_key=name, anchor_key=name,
            replace_models=tuple(replace))
    registered = {spec.source.resolve() for spec in specs.values()}
    # Any new world entry must be registered explicitly.
    for path in sorted(list(worlds_dir.glob('*.sdf'))
                       + list(worlds_dir.glob('*.world'))):
        try:
            root_element = ET.parse(path).getroot()
        except ET.ParseError:
            continue
        if root_element.find('world') is None:
            continue
        if path.resolve() not in registered:
            raise ValueError(f'unregistered simulation world: {path.name}')
    return specs


def _resolve_include(uri: str, assets: Path) -> Path:
    if not uri:
        raise ValueError('empty include uri')
    if uri.startswith('model://'):
        relative = uri.removeprefix('model://').strip('/')
        directory = assets / 'models' / relative
        config = directory / 'model.config'
        if config.is_file():
            try:
                cfg_root = ET.parse(config).getroot()
                sdf_name = cfg_root.findtext('sdf')
                if sdf_name:
                    candidate = directory / sdf_name.strip()
                    if candidate.is_file():
                        return candidate
            except ET.ParseError:
                pass
        candidate = directory / 'model.sdf'
        if candidate.is_file():
            return candidate
        # Allow direct file URI after model://.
        direct = assets / 'models' / relative
        if direct.is_file():
            return direct
        raise FileNotFoundError(f'unresolved model include: {uri}')
    candidate = (assets / 'worlds' / uri).resolve()
    if candidate.is_file():
        return candidate
    raise FileNotFoundError(f'unresolved include uri: {uri}')


def _rpy_matrix(rpy):
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def _compose_pose(first, second):
    """Compose two SDF poses ``[xyz, rpy]``: result = first * second."""
    def unpack(values):
        if values is None or not values.strip():
            return [0.0] * 6
        numbers = [float(v) for v in values.split()]
        if len(numbers) != 6:
            raise ValueError(f'invalid SDF pose: {values!r}')
        return numbers
    a = unpack(first)
    b = unpack(second)
    ra = _rpy_matrix(a[3:])
    rb = _rpy_matrix(b[3:])
    t = [a[i] + sum(ra[i][j] * b[j] for j in range(3)) for i in range(3)]
    r = [[sum(ra[i][k] * rb[k][j] for k in range(3)) for j in range(3)]
         for i in range(3)]
    # Rotation matrix to RPY (ZYX convention).
    cy = math.hypot(r[0][0], r[1][0])
    pitch = math.atan2(-r[2][0], cy)
    if cy > 1e-9:
        roll = math.atan2(r[2][1], r[2][2])
        yaw = math.atan2(r[1][0], r[0][0])
    else:
        roll = math.atan2(-r[1][2], r[1][1])
        yaw = 0.0
    return t + [roll, pitch, yaw]


def _format_pose(values):
    return ' '.join(f'{v:.9g}' for v in values)


def _expand_includes(parent: ET.Element, assets: Path, stack: tuple[Path, ...],
                     source_dir: Path, include_stats: dict) -> None:
    children = list(parent)
    for index, child in enumerate(children):
        if child.tag == 'include':
            uri = (child.findtext('uri') or '').strip()
            path = _resolve_include(uri, assets)
            if path.resolve() in stack:
                raise ValueError(f'recursive include detected: {path}')
            model_root = ET.parse(path).getroot()
            model = model_root.find('model')
            if model is None:
                raise ValueError(f'include has no model: {path}')
            nested = copy.deepcopy(model)
            name = child.findtext('name') or nested.get('name') or path.stem
            nested.set('name', name.strip())
            include_pose = child.findtext('pose')
            model_pose = nested.findtext('pose')
            if include_pose is not None or model_pose is not None:
                composed = _compose_pose(include_pose, model_pose)
                pose_el = nested.find('pose')
                if pose_el is None:
                    pose_el = ET.Element('pose')
                    nested.insert(0, pose_el)
                pose_el.text = _format_pose(composed)
            include_static = child.findtext('static')
            if include_static is not None:
                static_el = nested.find('static')
                if static_el is None:
                    static_el = ET.Element('static')
                    nested.insert(0, static_el)
                static_el.text = include_static.strip()
            # Expand any nested includes inside the included model.
            _expand_includes(nested, assets, stack + (path.resolve(),),
                             path.parent, include_stats)
            parent.remove(child)
            parent.insert(index, nested)
            include_stats['expanded'] += 1
            child = nested
        elif child.tag == 'model':
            _expand_includes(child, assets, stack, source_dir, include_stats)
    # Detect duplicate sibling model instance names.
    names = {}
    for child in list(parent):
        if child.tag != 'model':
            continue
        name = child.get('name')
        if not name:
            raise ValueError('model instance without name after include expansion')
        if name in names:
            raise ValueError(f'duplicate model instance name: {name}')
        names[name] = child


def load_world(spec: WorldSpec, assets: Path | str | None = None) -> ET.Element:
    """Load *spec* with recursive include expansion and return ``<world>``."""
    base = Path(assets) if assets is not None else spec.source.parent.parent
    tree = ET.parse(spec.source)
    root = tree.getroot()
    world = root.find('world')
    if world is None:
        raise ValueError(f'world file has no <world>: {spec.source}')
    stats = {'expanded': 0}
    _expand_includes(world, base, (spec.source.resolve(),),
                     spec.source.parent, stats)
    return world


def normalize_world(world: ET.Element, spec: WorldSpec) -> ET.Element:
    """Normalize plugins, static flags, materials, lighting and physics."""
    world = copy.deepcopy(world)
    world.set('name', f'pure_nav_{spec.name}')
    world_name = world.get('name')

    # Freeze all source geometry models for deterministic static collision.
    for model in world.findall('model'):
        static = model.find('static')
        if static is None:
            static = ET.SubElement(model, 'static')
        static.text = 'true'

    # Gazebo Sim 8 ignores legacy pose frame attributes and material scripts.
    for pose in world.findall('.//pose'):
        pose.attrib.pop('frame', None)
    for material in world.findall('.//material'):
        for child in list(material):
            if child.tag in ('script', 'shader'):
                material.remove(child)

    # Visual STL copies with unit normals; collision URIs stay untouched.
    for parent in world.iter():
        for visual in parent.findall('visual'):
            uri = visual.find('geometry/mesh/uri')
            if uri is not None and uri.text:
                uri.text = visual_uri(uri.text)

    # World-level plugins: drop legacy and install the native Sim 8 set.
    for plugin in list(world.findall('plugin')):
        world.remove(plugin)
    for system, filename in (
            ('Physics', 'physics'), ('UserCommands', 'user-commands'),
            ('SceneBroadcaster', 'scene-broadcaster'),
            ('Sensors', 'sensors'), ('Imu', 'imu')):
        plugin = ET.SubElement(world, 'plugin',
                               filename=f'gz-sim-{filename}-system',
                               name=f'gz::sim::systems::{system}')
        if system == 'Sensors':
            ET.SubElement(plugin, 'render_engine').text = 'ogre2'
    for plugin in world.findall('.//plugin'):
        filename = plugin.get('filename', '')
        filename = filename.removeprefix('lib').removesuffix('.so')
        if filename.startswith('ignition-gazebo-'):
            plugin.set('filename', filename.replace(
                'ignition-gazebo-', 'gz-sim-', 1))
        plugin.set('name', plugin.get('name', '').replace(
            'ignition::gazebo::', 'gz::sim::'))

    for physics in list(world.findall('physics')):
        world.remove(physics)
    physics = ET.SubElement(world, 'physics', name='default', type='ignored')
    ET.SubElement(physics, 'max_step_size').text = '0.001'
    ET.SubElement(physics, 'real_time_factor').text = '1'

    # Bright, neutral arena lighting: a missing/very dark <scene><ambient> is
    # the primary cause of black or near-black rendered camera frames.
    scene = world.find('scene')
    if scene is None:
        scene = ET.SubElement(world, 'scene')
    for tag, text in (
            ('ambient', '0.70 0.70 0.72 1'),
            ('background', '0.36 0.40 0.46 1'),
            ('shadows', 'false'), ('grid', 'false')):
        element = scene.find(tag)
        if element is None:
            element = ET.SubElement(scene, tag)
        element.text = text

    lights = world.findall('light')
    if not lights:
        light = ET.SubElement(world, 'light', name='sun', type='directional')
        ET.SubElement(light, 'cast_shadows').text = 'false'
        ET.SubElement(light, 'pose').text = '0 0 10 0 0 0'
        ET.SubElement(light, 'diffuse').text = '0.95 0.95 0.95 1'
        ET.SubElement(light, 'specular').text = '0.25 0.25 0.25 1'
        ET.SubElement(light, 'direction').text = '-0.3 0.2 -1'
    else:
        for light in lights:
            diffuse = light.find('diffuse')
            if diffuse is None:
                diffuse = ET.SubElement(light, 'diffuse')
            diffuse.text = '0.95 0.95 0.95 1'
            specular = light.find('specular')
            if specular is None:
                specular = ET.SubElement(light, 'specular')
            specular.text = '0.25 0.25 0.25 1'
            direction = light.find('direction')
            if direction is None:
                ET.SubElement(light, 'direction').text = '0 0 -1'
            shadows = light.find('cast_shadows')
            if shadows is not None:
                shadows.text = 'false'

    # Add a dedicated front fill light so forward-facing armor plates receive
    # physical diffuse illumination instead of relying only on emissive/ambient.
    fill = world.find("light[@name='arena_fill']")
    if fill is None:
        fill = ET.Element('light', name='arena_fill', type='directional')
        ET.SubElement(fill, 'cast_shadows').text = 'false'
        ET.SubElement(fill, 'pose').text = '0 0 12 0 0 0'
        ET.SubElement(fill, 'diffuse').text = '0.85 0.85 0.85 1'
        ET.SubElement(fill, 'specular').text = '0.15 0.15 0.15 1'
        ET.SubElement(fill, 'direction').text = '0.85 0.20 -0.55'
        # Insert after existing lights (or before models).
        insert_at = len(list(world))
        for index, child in enumerate(list(world)):
            if child.tag in ('model', 'include'):
                insert_at = index
                break
        world.insert(insert_at, fill)

    # Keep deterministic order: scene before light/models.
    return world
