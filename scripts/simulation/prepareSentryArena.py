#!/usr/bin/env python3
"""Generate the self-contained MuJoCo sentry course, in metres (Z up)."""
import argparse
import math
import struct
from pathlib import Path
import xml.etree.ElementTree as ET

ASSETS = Path(__file__).resolve().parents[2] / 'assets/simulation/models'
CAD = ASSETS / 'mujoco_sentry_robot'
RED, BLUE = '0.91 0.055 0.095 1', '0.05 0.32 0.93 1'
INK, STEEL = '0.09 0.13 0.19 1', '0.24 0.30 0.38 1'
ICE, WHITE = '0.37 0.72 1 1', '0.96 0.965 0.94 1'
ROAD, WALL = '0.65 0.64 0.59 1', '0.5 0.49 0.45 1'


def numbers(values):
    return ' '.join(f'{v:.9g}' for v in values)


def geom(body, shape, pos, size, color, group=1, **attrs):
    """Groups 0/1/2 are support, obstacles, overhead. 3/4/5 are excluded from rays."""
    if group in (3, 4):
        attrs.update(contype='0', conaffinity='0')
    return ET.SubElement(body, 'geom', type=shape, pos=numbers(pos),
                         size=numbers(size), rgba=color, group=str(group), **attrs)


def box(body, pos, full, color, group=1, yaw=0, **attrs):
    if yaw:
        attrs['euler'] = numbers([0, 0, yaw])
    return geom(body, 'box', pos, [v / 2 for v in full], color, group, **attrs)


def arena(world):
    # Reduced 28 x 15 m course. Every driveable surface and beam is a contact
    # geom. The decorative paint has neither contact nor lidar visibility.
    box(world, (0, 0, -.08), (28, 15, .16), ROAD, 0)
    for side, color in [(1, BLUE), (-1, RED)]:
        frame = ET.SubElement(world, 'body', euler=numbers([0, 0, 0 if side > 0 else math.pi]))
        box(frame, (13.93, 0, .4), (.14, 15, .8), INK)
        box(frame, (0, 7.43, .31), (28, .14, .62), INK)
        box(frame, (0, 7.35, .57), (27.8, .02, .065), color, 4)
        box(frame, (11.55, 0, .11), (2.1, 2.1, .22), WALL, yaw=math.pi/4)
        for z, radius, half, tint in [(.38, .86, .18, INK), (.6, .74, .05, color),
                                       (1.01, .52, .37, STEEL), (1.44, .65, .06, INK)]:
            geom(frame, 'cylinder', (11.55, 0, z), (radius, half), tint)
        for i in range(7):
            box(frame, (10.2 + .12*i, 2.65, .003), (.045, 1.32, .005), color, 4)
        for i in range(6):
            a = math.pi*i/3
            box(frame, (7.9+math.cos(a), math.sin(a), .002),
                (.045, 1.16, .004), WHITE, 4, a)
            box(frame, (7.9+.52*math.cos(a), .52*math.sin(a), .002),
                (.07, .48, .004), color, 4, a)
        # Raised lane at each long edge, approached by two 1:10 ramps.
        lane = ET.SubElement(frame, 'body', pos='0 6.4 0')
        box(lane, (0, 0, .1), (8, 1.84, .2), WHITE, 0)
        box(lane, (0, -.93, .29), (12, .14, .58), WALL)
        for sign in (-1, 1):
            angle = sign * math.atan(.1)
            # The centre of the TOP face must meet both flat sections.
            box(lane, (sign*5-.05*math.sin(angle), 0, .1-.05*math.cos(angle)),
                (math.hypot(2, .2), 1.84, .1), WHITE, 0, euler=numbers([0, angle, 0]))
            for edge in (-1, 1):
                box(lane, (sign*2, edge*.78, .202), (4, .042, .004),
                    color if sign == 1 else (RED if side == 1 else BLUE), 4)
            for i in range(4):
                box(lane, (sign*(1.4+.17*i), 0, .202), (.055, .66, .004), WALL, 4)
        for edge in (-1, 1):
            box(lane, (0, edge*.8, .37), (.29, .13, .34), INK)
        box(lane, (0, 0, .505), (.28, 1.72, .08), STEEL, 2,
            name='north_gate' if side == 1 else 'south_gate')
        for i in range(-6, 7):
            box(lane, (0, i*.12, .547), (.26, .064, .004), '1 .69 .09 1', 4, .34)
        # Recessed approach, red training drums and two outpost towers.
        box(frame, (-4.78, 2.52, .21), (.15, 4.35, .42), WALL, yaw=-.59)
        box(frame, (-4.78, 2.52, .425), (.09, 4.35, .01), color, 4, -.59)
        box(frame, (2.17, 4.48, .18), (2.6, .16, .36), WALL)
        for z, radius, height, tint in [(.09, .62, .09, WALL), (.27, .39, .09, INK),
                                       (.92, .19, .56, INK), (1.52, .22, .04, color),
                                       (1.71, .2, .15, INK)]:
            geom(frame, 'cylinder', (3.4, 4.15, z), (radius, height), tint)
        for i in range(3):
            a = i*2*math.pi/3
            box(frame, (3.4+.32*math.cos(a), 4.15+.32*math.sin(a), 1.29),
                (.39, .17, .12), STEEL, yaw=a)
        for x, y in [(-8.3, 4.15), (-6.4, 4.85), (8.45, 3.82), (2.85, 1.3)]:
            geom(frame, 'cylinder', (x, y, .28), (.4, .28), RED)
            for z in (.07, .49):
                geom(frame, 'cylinder', (x, y, z), (.403, .016), '1 .38 .35 1', 4)
        for x in (6.25, 9.85):
            box(frame, (x, 6.4, .002), (.055, 1.7, .004), color, 4)
    box(world, (0, 0, .18), (3.4, 1, .36), WALL, yaw=.77)
    for x in (-.72, .72):
        box(world, (x, x, 1.2), (.35, .35, 1.7), INK, yaw=.77)
    box(world, (0, 0, 2.1), (2.5, .24, .13), STEEL, yaw=.77)


def compact_mesh(source, directory):
    """Weld sub-3 mm detail for rendering only. MuJoCo caps STL at 200k faces."""
    import numpy as np
    records = np.fromfile(source, dtype='3f, (3,3)f, u2', offset=84)
    if len(records) < 16000:
        return source
    vertices = records['f1'].reshape(-1, 3)
    # Average original coordinates within each bin to avoid staircase edges.
    _, ids = np.unique(np.rint(vertices / .003).astype('i4'), axis=0, return_inverse=True)
    ids = ids.ravel()
    points = np.stack([np.bincount(ids, v) for v in vertices.T], axis=1)
    points /= np.bincount(ids)[:, None]
    faces = ids.reshape(-1, 3)
    faces = faces[(faces != np.roll(faces, 1, axis=1)).all(axis=1)]
    faces = faces[np.unique(np.sort(faces, axis=1), axis=0, return_index=True)[1]]
    a, b, c = points[faces].transpose(1, 0, 2)
    normals = np.cross(b - a, c - a)
    length = np.linalg.norm(normals, axis=1)
    keep = length > 1e-10
    records = np.zeros(keep.sum(), dtype=records.dtype)
    records['f1'] = points[faces[keep]]
    records['f0'] = normals[keep] / length[keep, None]
    out = directory / source.name
    if out.resolve() == source.resolve():
        raise ValueError('generated files must be outside the CAD source directory')
    with out.open('wb') as stream:
        stream.write(struct.pack('<80sI', b'pure-nav visual', len(records)))
        records.tofile(stream)
    return out


def sentry(root, world, cad, directory):
    # Sphere contacts approximate the omni rollers. Exclude self collisions,
    # retaining physical contacts with the floor, gate and static obstacles.
    robot = ET.SubElement(world, 'body', name='chassis', pos='-9.6 2.45 .044')
    ET.SubElement(robot, 'freejoint')
    asset = root.find('asset')
    actuator = root.find('actuator')
    urdf = ET.parse(CAD/'360_asm.urdf') if cad else None

    def visual(body, link, tint):
        if cad:
            file = urdf.find(f"link[@name='{link}']/visual/geometry/mesh").get('filename')
            ET.SubElement(asset, 'mesh', name=link, file=str(compact_mesh(CAD/file, directory)), inertia='shell')
            ET.SubElement(body, 'geom', type='mesh', mesh=link, rgba=tint,
                          group='3', contype='0', conaffinity='0', mass='0')

    def contact(body, shape, pos, size, name):
        geom(body, shape, pos, size, '0 0 0 0', 5, name=name, contype='2',
             conaffinity='1', friction='.01 .001 .0001', priority='1', mass='0')

    def inertia(body, mass, centre, diag):
        ET.SubElement(body, 'inertial', pos=centre, mass=str(mass), diaginertia=diag)

    inertia(robot, 10.1, '0 0 .04', '.25 .25 .48')
    visual(robot, '360_base', STEEL)
    contact(robot, 'cylinder', (0, 0, .076), (.304, .065), 'bumper')
    if not cad:
        geom(robot, 'cylinder', (0, 0, .064), (.26, .052), STEEL, 3)
    for i, name in enumerate(('RF_Wheel', 'LF_Wheel', 'LB_Wheel', 'RB_Wheel')):
        a = math.pi*i/2
        c, s = math.cos(a), math.sin(a)
        pos = (.241898*c, .241898*s, .02704)
        contact(robot, 'sphere', pos, (.06298,), 'wheel'+str(i))
        wheel = ET.SubElement(robot, 'body', pos=numbers(pos))
        inertia(wheel, .04, '0 0 0', '.0001 .0001 .0001')
        ET.SubElement(wheel, 'joint', name=name, axis=numbers((c, s, 0)))
        visual(wheel, name, INK)
        if not cad:
            geom(wheel, 'cylinder', (0, 0, 0), (.063, .035), INK, 3,
                 quat=numbers((.7071, -.7071*s, .7071*c, 0)))
        box(robot, (.277*c, .277*s, .092), (.024, .158, .081), INK, 3, a)
        for sign in (-1, 1):
            box(robot, (.293*c-sign*.059*s, .293*s+sign*.059*c, .092),
                (.009, .014, .077), '0 .77 1 1', 3, a)
    yaw = ET.SubElement(robot, 'body', pos='0 0 .055')
    inertia(yaw, 5.8, '-.04 0 .07', '.12 .12 .19')
    ET.SubElement(yaw, 'joint', name='yaw', axis='0 0 1')
    ET.SubElement(actuator, 'velocity', joint='yaw', kv='6', forcerange='-12 12')
    visual(yaw, 'yaw_base', ICE)
    if not cad:
        geom(yaw, 'cylinder', (0, 0, .083), (.232, .048), ICE, 3)
    lidar = ET.SubElement(yaw, 'body', pos='.08480694 -.18320106 .12005212')
    visual(lidar, 'MID360', INK)
    ET.SubElement(lidar, 'site', name='lidar', size='.006', rgba='0 0 0 0')
    sensor = ET.SubElement(root, 'sensor')
    ET.SubElement(sensor, 'accelerometer', site='lidar')
    ET.SubElement(sensor, 'gyro', site='lidar')
    base = ET.SubElement(yaw, 'body', pos='.05782073 0 .059')
    visual(base, 'yaw_link1', STEEL)
    # Parallel linkage from 360_asm.urdf. A single driven fold hinge carries
    # the payload, with its pitch counter-rotated to keep the head level.
    arm = ET.SubElement(base, 'body', pos='0 -.05 .033')
    inertia(arm, .58, '.084 .019 0', '.0018 .003 .003')
    ET.SubElement(arm, 'joint', name='fold', axis='0 1 0', range='-1.62 .02', armature='.008')
    ET.SubElement(actuator, 'position', joint='fold', kp='100', kv='3.6', forcerange='-12 12')
    visual(arm, 'yaw_link4', ICE)
    if not cad:
        box(arm, (.06, .02, 0), (.145, .074, .045), ICE, 3)
    head = ET.SubElement(arm, 'body', pos='.115 .008 0')
    inertia(head, 1.1, '.08 .042 0', '.004 .012 .013')
    ET.SubElement(head, 'joint', name='pitch', axis='0 1 0', range='-.025 1.625', armature='.006')
    ET.SubElement(actuator, 'position', joint='pitch', kp='100', kv='3', forcerange='-12 12')
    visual(head, 'small_pitch', STEEL)
    contact(head, 'box', (.077, .036, 0), (.151, .083, .032), 'head')
    if not cad:
        box(head, (.045, .036, 0), (.22, .12, .061), INK, 3)
        box(head, (.18, .04, 0), (.12, .035, .035), STEEL, 3)
    box(head, (.094, .089, .029), (.07, .016, .01), BLUE, 3)


def build(path, cad):
    root = ET.Element('mujoco', model='RMUC 2027 sentry course')
    ET.SubElement(root, 'compiler', angle='radian', autolimits='true')
    ET.SubElement(root, 'option', timestep='.002', integrator='implicitfast', iterations='30')
    defaults = ET.SubElement(root, 'default')
    ET.SubElement(defaults, 'geom', solref='.006 1', conaffinity='0')
    view = ET.SubElement(root, 'visual')
    ET.SubElement(view, 'global', offwidth='768', offheight='720', fovy='48')
    ET.SubElement(view, 'quality', shadowsize='2048', offsamples='2')
    ET.SubElement(view, 'headlight', diffuse='.45 .45 .45', ambient='.42 .42 .42',
                  specular='.1 .1 .1')
    ET.SubElement(view, 'map', znear='.002', zfar='3')
    ET.SubElement(root, 'asset')
    world = ET.SubElement(root, 'worldbody')
    ET.SubElement(world, 'light', type='directional', pos='0 0 8', dir='.3 -.5 -1',
                  diffuse='.46 .45 .43', specular='.1 .1 .1')
    ET.SubElement(root, 'actuator')
    arena(world)
    sentry(root, world, cad, path.resolve().parent)
    ET.indent(root)
    ET.ElementTree(root).write(path, encoding='utf-8')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--simple', action='store_true', help='use primitive visuals without CAD')
    args = parser.parse_args()
    build(args.output, not args.simple and (CAD / '360_asm.urdf').is_file())
