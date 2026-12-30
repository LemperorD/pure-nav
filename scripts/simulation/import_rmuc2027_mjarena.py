#!/usr/bin/env python3
"""Import CosmosMount/rmuc2027_mjarena into pure-nav (Gazebo Sim + MuJoCo).

Converts the MuJoCo binary visual meshes (``visual_*.msh``) and side closure
meshes (``closure_assets.xml``) into:
  1. ``assets/simulation/mujoco/rmuc2027_mjarena/`` — verbatim MJCF for MuJoCo.
  2. ``assets/simulation/models/rmuc2027_mjarena/`` — color-grouped binary STL
     visuals (unit-normalized normals for Gazebo Harmonic Ogre2), decimated
     static collision mesh, and separated Red/Blue outpost rotor meshes so
     ``pn_outpost_red`` / ``pn_outpost_blue`` spin cleanly around ``spin_joint``
     while preserving the realistic pedestal, top dart-detector cap, base, and
     energy rune.
  3. ``assets/simulation/worlds/rmuc2027_mjarena.sdf`` — Gazebo Sim 8 world.
"""
from __future__ import annotations

import argparse
from collections import defaultdict
import json
import math
from pathlib import Path
import shutil
import struct
import subprocess
import xml.etree.ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
ASSETS = ROOT / 'assets/simulation'

# Exact outpost spin-axis centers (m) and tiered armor offsets matching
# RMUC 2027 V1.0.0 CAD (Red on -X, Blue on +X, field centered at origin).
OUTPOST_SPEC = {
    'red': {
        'center': (-3.099304, -3.894649, 1.45744),
        'radius': 0.276,
        'mesh_indices': tuple(range(27, 43)),
        'force_rotor_indices': frozenset({34, 40, 41}),
        # Local poses (x, y, z, roll, pitch, yaw) of the 3 tiered armor plates
        # relative to outpost center at zero rotor phase.
        'armor_poses': (
            (-0.275034, 0.004030, -0.101901, -0.027103, 0.261708, 3.134579),
            (0.136452, -0.238831, 0.095938, 0.013637, 0.284448, -1.043519),
            (0.136428, 0.238845, 0.005962, 0.013472, 0.239105, 1.050537),
        ),
    },
    'blue': {
        'center': (3.099290, 3.894649, 1.45744),
        'radius': 0.276,
        'mesh_indices': tuple(range(43, 59)),
        'force_rotor_indices': frozenset({50, 56, 57}),
        'armor_poses': (
            (0.275033, -0.004030, -0.101901, -0.027103, 0.261708, -0.007014),
            (-0.136452, 0.238831, 0.095938, 0.013637, 0.284448, 2.098074),
            (-0.136429, -0.238845, 0.005962, 0.013472, 0.239105, -2.091056),
        ),
    },
}

ROTOR_Z_MIN = 1.25
ROTOR_Z_MAX = 1.65
ROTOR_R_MIN = 0.175
FORCE_ROTOR_Z_MIN = 1.20


def read_msh(path: Path) -> tuple[np.ndarray, np.ndarray]:
    """Read a MuJoCo binary ``.msh`` file and return ``(verts[N,3], faces[M,3])``."""
    with path.open('rb') as fp:
        nvert, nnormal, ntex, nface = struct.unpack('<4i', fp.read(16))
        verts = np.frombuffer(fp.read(nvert * 12), dtype='<f4').reshape(-1, 3).copy()
        fp.seek(16 + nvert * 12 + nnormal * 12 + ntex * 8)
        faces = np.frombuffer(fp.read(nface * 12), dtype='<i4').reshape(-1, 3).copy()
    return verts, faces


def write_binary_stl(path: Path, triangles: np.ndarray, header_text: str = 'rmuc2027_mjarena') -> int:
    """Write ``triangles`` of shape ``(M, 3, 3)`` as binary STL with unit normals."""
    tris = np.asarray(triangles, dtype='<f4')
    count = int(tris.shape[0])
    if count == 0:
        return 0
    v0 = tris[:, 0, :]
    v1 = tris[:, 1, :]
    v2 = tris[:, 2, :]
    normals = np.cross(v1 - v0, v2 - v0).astype(np.float64)
    lengths = np.linalg.norm(normals, axis=1, keepdims=True)
    valid = lengths[:, 0] > 1e-12
    normals[valid] /= lengths[valid]
    normals[~valid] = (0.0, 0.0, 1.0)

    dtype = np.dtype([
        ('normal', '<3f4'),
        ('v0', '<3f4'),
        ('v1', '<3f4'),
        ('v2', '<3f4'),
        ('attr', '<u2'),
    ])
    records = np.empty(count, dtype=dtype)
    records['normal'] = normals.astype('<f4')
    records['v0'] = v0
    records['v1'] = v1
    records['v2'] = v2
    records['attr'] = 0

    path.parent.mkdir(parents=True, exist_ok=True)
    header = header_text.encode('ascii', 'replace')[:80].ljust(80, b'\0')
    with path.open('wb') as fp:
        fp.write(header)
        fp.write(struct.pack('<I', count))
        records.tofile(fp)
    return count


def decimate_triangles_grid(triangles: np.ndarray, voxel_m: float = 0.015) -> np.ndarray:
    """Fast vertex-clustering decimation in pure NumPy for Gazebo collision."""
    if voxel_m <= 0.0 or len(triangles) < 1000:
        return triangles
    flat = triangles.reshape(-1, 3).astype(np.float64)
    keys = np.floor(flat / voxel_m).astype(np.int64)
    # Pack 3D voxel keys into structured array for fast unique.
    _, inv = np.unique(keys, axis=0, return_inverse=True)
    n_unique = int(inv.max()) + 1
    counts = np.bincount(inv, minlength=n_unique).astype(np.float64)
    avg = np.column_stack([
        np.bincount(inv, weights=flat[:, 0], minlength=n_unique),
        np.bincount(inv, weights=flat[:, 1], minlength=n_unique),
        np.bincount(inv, weights=flat[:, 2], minlength=n_unique),
    ]) / counts[:, None]

    faces = inv.reshape(-1, 3)
    non_deg = (faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2]) & (faces[:, 0] != faces[:, 2])
    faces = faces[non_deg]
    # Remove exact duplicate triangles regardless of vertex order.
    sorted_faces = np.sort(faces, axis=1)
    _, keep = np.unique(sorted_faces, axis=0, return_index=True)
    faces = faces[np.sort(keep)]
    return avg[faces].astype(np.float32)


def _color_key(rgba: tuple[float, float, float, float]) -> tuple[float, ...]:
    return tuple(round(c, 3) for c in rgba)


def _is_emissive_color(rgba: tuple[float, float, float, float]) -> bool:
    r, g, b, _ = rgba
    # Bright red, blue, cyan, or green indicator/light strips.
    if r > 0.85 and g < 0.15 and b < 0.15:
        return True
    if b > 0.85 and r < 0.15 and g < 0.15:
        return True
    if g > 0.85 and b > 0.85 and r < 0.15:
        return True
    if g > 0.85 and r < 0.15 and b < 0.15:
        return True
    return False


def _add_material(visual: ET.Element, rgba: tuple[float, float, float, float]) -> None:
    r, g, b, a = rgba
    mat = ET.SubElement(visual, 'material')
    ET.SubElement(mat, 'ambient').text = f'{r * 0.55:.4f} {g * 0.55:.4f} {b * 0.55:.4f} {a:.3f}'
    ET.SubElement(mat, 'diffuse').text = f'{r:.4f} {g:.4f} {b:.4f} {a:.3f}'
    ET.SubElement(mat, 'specular').text = '0.18 0.18 0.18 1'
    if _is_emissive_color(rgba):
        ET.SubElement(mat, 'emissive').text = f'{r * 0.65:.4f} {g * 0.65:.4f} {b * 0.65:.4f} 1'


def _load_closure_triangles(arena_mjcf: Path) -> dict[tuple[float, ...], list[np.ndarray]]:
    """Parse inline closure meshes & poses from closure_assets/geoms.xml."""
    assets_tree = ET.parse(arena_mjcf / 'closure_assets.xml')
    mesh_data: dict[str, tuple[np.ndarray, np.ndarray]] = {}
    for mesh_el in assets_tree.findall('.//mesh'):
        name = mesh_el.get('name')
        v_text = mesh_el.get('vertex')
        f_text = mesh_el.get('face')
        if not name or not v_text or not f_text:
            continue
        verts = np.fromstring(v_text, sep=' ', dtype=np.float32).reshape(-1, 3)
        faces = np.fromstring(f_text, sep=' ', dtype=np.int32).reshape(-1, 3)
        mesh_data[name] = (verts, faces)

    geoms_tree = ET.parse(arena_mjcf / 'closure_geoms.xml')
    grouped: dict[tuple[float, ...], list[np.ndarray]] = defaultdict(list)
    for geom_el in geoms_tree.findall('.//geom'):
        if geom_el.get('class') != 'visual':
            continue
        mesh_name = geom_el.get('mesh')
        if mesh_name not in mesh_data:
            continue
        verts, faces = mesh_data[mesh_name]
        pos = np.fromstring(geom_el.get('pos', '0 0 0'), sep=' ', dtype=np.float32)
        rgba = tuple(float(x) for x in geom_el.get('rgba', '0.65 0.68 0.72 1').split())
        tris = (verts + pos)[faces]
        grouped[_color_key(rgba)].append(tris)
    return grouped


def _git_head(repo_dir: Path) -> str:
    try:
        return subprocess.check_output(
            ['git', '-C', str(repo_dir), 'rev-parse', 'HEAD'],
            text=True, stderr=subprocess.DEVNULL).strip()
    except Exception:
        return 'unknown'


def import_arena(source_dir: Path, collision_voxel_m: float = 0.015,
                 copy_mujoco: bool = True) -> dict:
    arena_mjcf = source_dir / 'rmuc2027_mjarena' / 'arena_mjcf'
    if not (arena_mjcf / 'model.xml').is_file():
        raise FileNotFoundError(f'missing arena_mjcf/model.xml under {source_dir}')

    # 1. Copy verbatim MuJoCo MJCF assets for native MujocoSim backend.
    mj_dest = ASSETS / 'mujoco' / 'rmuc2027_mjarena'
    if copy_mujoco:
        if mj_dest.exists():
            shutil.rmtree(mj_dest)
        shutil.copytree(arena_mjcf, mj_dest)

    # 2. Convert visual meshes + closures into Gazebo Sim model with split outpost rotors.
    model_dir = ASSETS / 'models' / 'rmuc2027_mjarena'
    meshes_dir = model_dir / 'meshes'
    if model_dir.exists():
        shutil.rmtree(model_dir)
    meshes_dir.mkdir(parents=True, exist_ok=True)

    visual_tree = ET.parse(arena_mjcf / 'visual_geoms.xml')
    outpost_index_map: dict[int, str] = {}
    for side, spec in OUTPOST_SPEC.items():
        for idx in spec['mesh_indices']:
            outpost_index_map[idx] = side

    static_by_color: dict[tuple[float, ...], list[np.ndarray]] = defaultdict(list)
    rotor_by_side_color: dict[str, dict[tuple[float, ...], list[np.ndarray]]] = {
        'red': defaultdict(list),
        'blue': defaultdict(list),
    }
    collision_chunks: list[np.ndarray] = []

    for geom_el in visual_tree.getroot().findall('geom'):
        name = geom_el.get('name', '')
        rgba = tuple(float(x) for x in geom_el.get('rgba', '0.65 0.68 0.72 1').split())
        ckey = _color_key(rgba)
        msh_path = arena_mjcf / 'assets' / f'{name}.msh'
        verts, faces = read_msh(msh_path)
        tris = verts[faces]

        idx = int(name.split('_')[1]) if name.startswith('visual_') else -1
        if idx in outpost_index_map:
            side = outpost_index_map[idx]
            spec = OUTPOST_SPEC[side]
            cx, cy, cz = spec['center']
            centroids = tris.mean(axis=1)
            r = np.hypot(centroids[:, 0] - cx, centroids[:, 1] - cy)
            z = centroids[:, 2]
            if idx in spec['force_rotor_indices']:
                is_rotor = z >= FORCE_ROTOR_Z_MIN
            else:
                is_rotor = (z >= ROTOR_Z_MIN) & (z <= ROTOR_Z_MAX) & (r >= ROTOR_R_MIN)
            if np.any(is_rotor):
                local_tris = tris[is_rotor] - np.array([cx, cy, cz], dtype=np.float32)
                rotor_by_side_color[side][ckey].append(local_tris)
            if np.any(~is_rotor):
                st_tris = tris[~is_rotor]
                static_by_color[ckey].append(st_tris)
                # Exclude the entire rotor swept cylinder from static collision so the
                # spinning rotor_collision / armor boxes never jam against the inner shaft.
                st_c = st_tris.mean(axis=1)
                st_r = np.hypot(st_c[:, 0] - cx, st_c[:, 1] - cy)
                st_z = st_c[:, 2]
                clear_of_rotor = ~((st_z >= 1.18) & (st_z <= 1.68) & (st_r <= 0.34))
                if np.any(clear_of_rotor):
                    collision_chunks.append(st_tris[clear_of_rotor])
        else:
            static_by_color[ckey].append(tris)
            collision_chunks.append(tris)

    # Merge side closures (both visual and collision).
    for ckey, chunks in _load_closure_triangles(arena_mjcf).items():
        static_by_color[ckey].extend(chunks)
        collision_chunks.extend(chunks)

    # Write static visual STL files grouped by color.
    static_visual_entries = []
    total_static_visual_tris = 0
    for i, (ckey, chunks) in enumerate(sorted(static_by_color.items())):
        merged = np.concatenate(chunks, axis=0)
        filename = f'arena_visual_{i:02d}.stl'
        count = write_binary_stl(meshes_dir / filename, merged, f'rmuc2027_mjarena visual {i}')
        total_static_visual_tris += count
        static_visual_entries.append((f'visual_{i:02d}', filename, ckey, count))

    # Write decimated static collision mesh.
    all_collision = np.concatenate(collision_chunks, axis=0)
    decimated_collision = decimate_triangles_grid(all_collision, collision_voxel_m)
    collision_tris = write_binary_stl(
        meshes_dir / 'arena_collision.stl', decimated_collision,
        'rmuc2027_mjarena static collision')

    # Write Red and Blue outpost rotor visual meshes (local to spin_joint center).
    rotors_meta = {}
    for side, spec in OUTPOST_SPEC.items():
        rotor_entries = []
        rotor_tris = 0
        for i, (ckey, chunks) in enumerate(sorted(rotor_by_side_color[side].items())):
            merged = np.concatenate(chunks, axis=0)
            filename = f'outpost_{side}_rotor_{i:02d}.stl'
            count = write_binary_stl(meshes_dir / filename, merged,
                                     f'rmuc2027_mjarena {side} outpost rotor {i}')
            rotor_tris += count
            rotor_entries.append({
                'name': f'rotor_mesh_{i:02d}',
                'uri': f'model://rmuc2027_mjarena/meshes/{filename}',
                'rgba': list(ckey),
                'triangles': count,
            })
        rotors_meta[side] = {
            'center': list(spec['center']),
            'radius': spec['radius'],
            'armor_poses': [list(p) for p in spec['armor_poses']],
            'visuals': rotor_entries,
            'total_triangles': rotor_tris,
        }

    (model_dir / 'outpost_rotors.json').write_text(
        json.dumps(rotors_meta, indent=2) + '\n', encoding='utf-8')

    # Write model.config
    cfg_root = ET.Element('model')
    ET.SubElement(cfg_root, 'name').text = 'rmuc2027_mjarena'
    ET.SubElement(cfg_root, 'version').text = '1.0'
    ET.SubElement(cfg_root, 'sdf', version='1.7').text = 'model.sdf'
    ET.SubElement(cfg_root, 'description').text = (
        'RMUC 2027 arena imported from CosmosMount/rmuc2027_mjarena '
        'with separated rotating outpost rotors.')
    ET.indent(cfg_root, space='  ')
    ET.ElementTree(cfg_root).write(
        model_dir / 'model.config', encoding='utf-8', xml_declaration=True)

    # Write model.sdf
    sdf_root = ET.Element('sdf', version='1.7')
    model_el = ET.SubElement(sdf_root, 'model', name='rmuc2027_mjarena')
    ET.SubElement(model_el, 'static').text = 'true'
    link_el = ET.SubElement(model_el, 'link', name='arena')

    coll = ET.SubElement(link_el, 'collision', name='arena_collision')
    c_geom = ET.SubElement(coll, 'geometry')
    c_mesh = ET.SubElement(c_geom, 'mesh')
    ET.SubElement(c_mesh, 'uri').text = 'model://rmuc2027_mjarena/meshes/arena_collision.stl'
    surface = ET.SubElement(coll, 'surface')
    friction = ET.SubElement(surface, 'friction')
    ode = ET.SubElement(friction, 'ode')
    ET.SubElement(ode, 'mu').text = '0.8'
    ET.SubElement(ode, 'mu2').text = '0.8'

    for vname, filename, ckey, _ in static_visual_entries:
        vis = ET.SubElement(link_el, 'visual', name=vname)
        v_geom = ET.SubElement(vis, 'geometry')
        v_mesh = ET.SubElement(v_geom, 'mesh')
        ET.SubElement(v_mesh, 'uri').text = f'model://rmuc2027_mjarena/meshes/{filename}'
        _add_material(vis, ckey)

    ET.indent(sdf_root, space='  ')
    ET.ElementTree(sdf_root).write(
        model_dir / 'model.sdf', encoding='utf-8', xml_declaration=True)

    # Write world SDF
    world_root = ET.Element('sdf', version='1.7')
    world_el = ET.SubElement(world_root, 'world', name='rmuc2027_mjarena')
    physics = ET.SubElement(world_el, 'physics', name='default_physics', type='ode')
    ET.SubElement(physics, 'max_step_size').text = '0.002'
    ET.SubElement(physics, 'real_time_factor').text = '1.0'
    ET.SubElement(physics, 'real_time_update_rate').text = '500'

    scene = ET.SubElement(world_el, 'scene')
    ET.SubElement(scene, 'ambient').text = '0.45 0.45 0.45 1'
    ET.SubElement(scene, 'background').text = '0.78 0.80 0.84 1'
    ET.SubElement(scene, 'shadows').text = 'true'

    light = ET.SubElement(world_el, 'light', type='directional', name='sun')
    ET.SubElement(light, 'cast_shadows').text = 'true'
    ET.SubElement(light, 'pose').text = '0 0 12 0 0 0'
    ET.SubElement(light, 'diffuse').text = '0.85 0.85 0.85 1'
    ET.SubElement(light, 'specular').text = '0.2 0.2 0.2 1'
    ET.SubElement(light, 'direction').text = '-0.3 0.2 -0.9'

    inc = ET.SubElement(world_el, 'include')
    ET.SubElement(inc, 'uri').text = 'model://rmuc2027_mjarena'
    ET.SubElement(inc, 'name').text = 'rmuc2027_mjarena'

    ET.indent(world_root, space='  ')
    world_path = ASSETS / 'worlds' / 'rmuc2027_mjarena.sdf'
    ET.ElementTree(world_root).write(
        world_path, encoding='utf-8', xml_declaration=True)

    commit = _git_head(source_dir)
    (model_dir / 'SOURCE.md').write_text(
        '# RMUC 2027 Arena (CosmosMount/rmuc2027_mjarena)\n\n'
        '- Upstream: `https://github.com/CosmosMount/rmuc2027_mjarena.git`\n'
        f'- Imported commit: `{commit}`\n'
        '- License notice: derived from RoboMaster official `RMUC2027_V1.0.0.stp` '
        '(CC BY-NC-SA 4.0); kept local and gitignored under `assets/simulation/`.\n'
        '- Outpost rotors: Red (`visual_027..042`) and Blue (`visual_043..058`) '
        f'split at `z in [{ROTOR_Z_MIN}, {ROTOR_Z_MAX}]`, `r >= {ROTOR_R_MIN}` m '
        'so `pn_outpost_red` / `pn_outpost_blue` spin around `spin_joint` while '
        'preserving the realistic pedestal, top dart-detector cap, base, and rune.\n',
        encoding='utf-8')

    return {
        'commit': commit,
        'static_visual_groups': len(static_visual_entries),
        'static_visual_triangles': total_static_visual_tris,
        'collision_triangles': collision_tris,
        'red_rotor_triangles': rotors_meta['red']['total_triangles'],
        'blue_rotor_triangles': rotors_meta['blue']['total_triangles'],
        'world_sdf': str(world_path),
        'mujoco_dir': str(mj_dest) if copy_mujoco else None,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, default=Path('/tmp/rmuc2027_mjarena'),
                        help='Local clone of CosmosMount/rmuc2027_mjarena')
    parser.add_argument('--collision-voxel-m', type=float, default=0.015,
                        help='Vertex-clustering voxel size (m) for Gazebo collision mesh')
    parser.add_argument('--skip-mujoco', action='store_true',
                        help='Skip copying verbatim MJCF assets to assets/simulation/mujoco/')
    args = parser.parse_args()
    summary = import_arena(args.source,
                           collision_voxel_m=args.collision_voxel_m,
                           copy_mujoco=not args.skip_mujoco)
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
