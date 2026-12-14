#!/usr/bin/env python3
"""Build a rigid navigation proxy from a Y-up STEP assembly on RMUL 2026."""

import argparse
import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET

from OCP.Bnd import Bnd_Box
from OCP.BRep import BRep_Builder
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPControl import STEPControl_Reader
from OCP.StlAPI import StlAPI_Writer
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS_Compound


ASSETS = Path(__file__).resolve().parents[1] / 'assets'
WORLD = ASSETS / 'simulation/mujoco/rmul_2026.xml'
COLORS = {
    'wheels': '0.09 0.12 0.16 1',
    'frame': '0.04 0.41 0.56 1',
    'trim': '0.98 0.45 0.11 1',
    'structure': '0.76 0.84 0.89 1',
}


def bounds(shape):
    box = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape, box, False, False)
    return box.Get()


def material(shape):
    left, bottom, _, right, top, _ = bounds(shape)
    if bottom < -70:
        return 'wheels'
    if right - left > 400:
        return 'frame'
    return 'trim' if top - bottom < 60 else 'structure'


def load_assembly(path):
    reader = STEPControl_Reader()
    if reader.ReadFile(str(path)) != IFSelect_RetDone or not reader.TransferRoots():
        raise ValueError(f'Cannot load STEP assembly: {path}')
    assembly = reader.OneShape()
    builder = BRep_Builder()
    groups = {}
    solids = TopExp_Explorer(assembly, TopAbs_SOLID)
    count = 0
    while solids.More():
        shape = solids.Current()
        name = material(shape)
        if name not in groups:
            groups[name] = TopoDS_Compound()
            builder.MakeCompound(groups[name])
        builder.Add(groups[name], shape)
        count += 1
        solids.Next()
    if not count:
        raise ValueError('STEP has no solids')
    print(f'{count} solids, {len(groups)} visual meshes')
    return bounds(assembly), groups


def convert(source, output, tolerance):
    (xmin, ymin, zmin, xmax, ymax, zmax), groups = load_assembly(source)
    length = math.ceil(2 * max(abs(xmin), abs(xmax)))
    width = math.ceil(2 * max(abs(zmin), abs(zmax)))
    height = math.ceil(ymax - ymin)
    if not (0 < -ymin < 2000 and 0 < min(length, width, height)
            and max(length, width, height) < 3000):
        raise ValueError('Check CAD units, origin and Y-up convention')
    base_height = round(-ymin / 1000, 8)
    output.mkdir(parents=True, exist_ok=True)
    tree = ET.parse(WORLD)
    root = tree.getroot()
    root.set('model', 'step_chassis_rmul_2026')
    assets = root.find('asset')
    field = assets.find('mesh[@name="field"]')
    field.set('file', os.path.relpath(WORLD.parent / field.get('file'), output))
    visual = ET.SubElement(root, 'visual')
    ET.SubElement(visual, 'headlight', ambient='0.45 0.45 0.48',
                  diffuse='0.45 0.45 0.45', specular='0.16 0.16 0.16')
    ET.SubElement(visual, 'map', znear='0.002')
    root.find('worldbody/body[@name="field"]/geom').set('rgba', '0.49 0.56 0.63 1')
    ET.SubElement(root.find('worldbody'), 'light', pos='0 0 7', dir='0.11 -0.09 -1',
                  directional='true', diffuse='0.53 0.53 0.5', specular='0.15 0.15 0.15')
    chassis = root.find('worldbody/body[@name="chassis"]')
    chassis.set('pos', f'-4.4 2.9 {0.5 + base_height:.8f}')
    for geom in chassis.findall('geom'):
        chassis.remove(geom)
    chassis.find('site[@name="lidar"]').set('size', '0.012')
    chassis.find('site[@name="lidar"]').set('rgba', '0 0 0 0')
    writer = StlAPI_Writer()
    writer.ASCIIMode = False
    for name, compound in groups.items():
        path = output / f'{name}.stl'
        mesh = BRepMesh_IncrementalMesh(compound, tolerance, False, 0.3, False)
        if not mesh.IsDone() or not writer.Write(compound, str(path)):
            raise RuntimeError(f'Could not tessellate {name}')
        ET.SubElement(assets, 'mesh', name=name, file=path.name,
                      scale='0.001 0.001 0.001')
        ET.SubElement(chassis, 'geom', name=name, type='mesh', mesh=name,
                      quat='1 1 0 0', rgba=COLORS[name], contype='0', conaffinity='0')
    ET.indent(tree, space='  ')
    (output / 'scene.xml').write_text(ET.tostring(root, encoding='unicode') + '\n',
                                     encoding='utf-8')
    config = f'''version: 1
backend: mujoco
world: scene.xml
model: chassis
step_size_s: 0.001
base_height_m: {base_height}
navigation_envelope:
  length_m: {length / 1000}
  width_m: {width / 1000}
  height_m: {height / 1000}
'''
    (output / 'navigation.yaml').write_text(config, encoding='utf-8')
    print(f'{output}: {length} x {width} x {height} mm, origin {base_height} m')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--step', type=Path, default=ASSETS / '简化模型.STEP')
    parser.add_argument('--output', type=Path, default=WORLD.parent / 'step_chassis')
    parser.add_argument('--deflection-mm', type=float, default=0.3)
    args = parser.parse_args()
    if not math.isfinite(args.deflection_mm) or args.deflection_mm <= 0:
        parser.error('deflection must be finite and positive')
    convert(args.step, args.output, args.deflection_mm)
