#!/usr/bin/env python3
"""Independent geometry/scoring helpers for E3 rendered-vision experiments."""
from __future__ import annotations

import math
import re

import numpy as np


def percentile(values, q):
    values = sorted(float(v) for v in values if math.isfinite(float(v)))
    if not values:
        return None
    index = min(len(values) - 1, max(0, int(math.ceil(q * len(values))) - 1))
    return values[index]


def rmse(values):
    values = [float(v) for v in values if math.isfinite(float(v))]
    if not values:
        return None
    return math.sqrt(sum(v * v for v in values) / len(values))


def quat_rotate(q_wxyz, v):
    w, x, y, z = q_wxyz
    vx, vy, vz = v
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (vx + w * tx + (y * tz - z * ty),
            vy + w * ty + (z * tx - x * tz),
            vz + w * tz + (x * ty - y * tx))


def quat_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw)


def quat_conj(q):
    return (q[0], -q[1], -q[2], -q[3])


def rpy_to_quat(r, p, y):
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    return (cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy)


def pose_from_text(text):
    if not text or not text.strip():
        return (0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
    values = [float(v) for v in text.split()]
    if len(values) != 6:
        raise ValueError(f'invalid pose: {text!r}')
    return (values[0], values[1], values[2],
            *rpy_to_quat(values[3], values[4], values[5]))


def pose_tuple(pose):
    t = pose['position']
    q = pose['orientation']
    return (float(t[0]), float(t[1]), float(t[2]),
            float(q[0]), float(q[1]), float(q[2]), float(q[3]))


def compose(a, b):
    q = quat_mul(a[3:], b[3:])
    offset = quat_rotate(a[3:], b[:3])
    return (a[0] + offset[0], a[1] + offset[1], a[2] + offset[2],
            q[0], q[1], q[2], q[3])


def invert(a):
    qc = quat_conj(a[3:])
    t = quat_rotate(qc, (-a[0], -a[1], -a[2]))
    return (t[0], t[1], t[2], qc[0], qc[1], qc[2], qc[3])


def link_local_transform(model, from_link, to_link):
    """Resolve fixed/revolute-zero joint chain pose from *from_link* to *to_link*."""
    joints = {}
    for joint in model.findall('joint'):
        parent = joint.findtext('parent')
        child = joint.findtext('child')
        if not parent or not child:
            continue
        pose_el = joint.find('pose')
        pose = pose_from_text(pose_el.text if pose_el is not None else None)
        child_link = model.find(f"link[@name='{child}']")
        if child_link is not None:
            link_pose_el = child_link.find('pose')
            link_pose = pose_from_text(
                link_pose_el.text if link_pose_el is not None else None)
            pose = compose(link_pose, pose)
        joints[child] = (parent, pose)

    def resolve(link):
        if link == from_link:
            return (0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
        if link not in joints:
            raise ValueError(f'link {link} not connected to {from_link}')
        parent, pose = joints[link]
        return compose(resolve(parent), pose)

    return resolve(to_link)


def armors_from_actor_truth(target_model, chassis_pose):
    armors = []
    for link in target_model.findall('link'):
        name = link.get('name', '')
        if not re.fullmatch(r'armor_\d+', name):
            continue
        try:
            local = link_local_transform(target_model, 'chassis', name)
        except ValueError:
            continue
        center_local = compose(local, (0, 0, 0.0625, 1, 0, 0, 0))
        world = compose(chassis_pose, center_local)
        normal = np.array(quat_rotate(world[3:], (1, 0, 0)),
                          dtype=float)
        armors.append({'name': name, 'center': np.array(world[:3],
                                                        dtype=float),
                       'normal': normal})
    return armors


def project_point(camera_pose, intrinsics, point):
    q = tuple(camera_pose['orientation'])
    t = np.array(camera_pose['position'], dtype=float)
    rel = np.array(point, dtype=float) - t
    pc = np.array(quat_rotate(quat_conj(q), tuple(rel)), dtype=float)
    if pc[2] <= 0.05:
        return None
    fx, fy, cx, cy = intrinsics
    return np.array([fx * pc[0] / pc[2] + cx,
                     fy * pc[1] / pc[2] + cy]), pc


def match_detections_to_armors(record, target_model):
    """Independently match detections against projected actor-truth armors."""
    intrinsics = record['intrinsics']
    camera_pose = record['camera_pose']
    actors = record.get('actors') or []
    actor = next((a for a in actors
                  if a.get('model_name') == 'autoaim_target_robot'), None)
    if actor is None:
        return [], []
    chassis_pose = pose_tuple(actor['pose'])
    armors = armors_from_actor_truth(target_model, chassis_pose)
    cam_pos = np.array(camera_pose['position'], dtype=float)
    visible = []
    for armor in armors:
        projected = project_point(camera_pose, intrinsics, armor['center'])
        if projected is None:
            continue
        pixel, _pc = projected
        if not (-200 <= pixel[0] <= record['image_size'][0] + 200
                and -200 <= pixel[1] <= record['image_size'][1] + 200):
            continue
        view = cam_pos - armor['center']
        view_norm = np.linalg.norm(view)
        if view_norm < 1e-6:
            continue
        cos_view = float(np.dot(armor['normal'], view / view_norm))
        if cos_view < 0.1:
            continue
        visible.append({'name': armor['name'], 'pixel': pixel,
                        'cos_view': cos_view,
                        'distance_m': float(np.linalg.norm(view))})
    matches = []
    for det in record.get('detections', []):
        box = det.get('box')
        if not box or len(box) != 4:
            continue
        center = np.array([box[0] + box[2] / 2.0,
                           box[1] + box[3] / 2.0])
        best = None
        for armor in visible:
            dist = float(np.linalg.norm(center - armor['pixel']))
            size = max(box[2], box[3], 20.0)
            if dist <= max(0.45 * size, 25.0):
                if best is None or dist < best[0]:
                    best = (dist, armor)
        if best is not None:
            matches.append({'detection': det, 'armor': best[1],
                            'pixel_distance': best[0]})
    return visible, matches


def camera_axis_error_deg(record, target_model):
    actors = record.get('actors') or []
    actor = next((a for a in actors
                  if a.get('model_name') == 'autoaim_target_robot'), None)
    if actor is None:
        return None
    chassis_pose = pose_tuple(actor['pose'])
    armors = armors_from_actor_truth(target_model, chassis_pose)
    camera_pose = record['camera_pose']
    cam_pos = np.array(camera_pose['position'], dtype=float)
    camera_q = tuple(camera_pose['orientation'])
    forward = np.array(quat_rotate(camera_q, (0, 0, 1)), dtype=float)
    best = None
    for armor in armors:
        direction = armor['center'] - cam_pos
        norm = np.linalg.norm(direction)
        if norm < 1e-6:
            continue
        cos_angle = max(-1.0, min(1.0,
                                  float(np.dot(forward, direction / norm))))
        angle = math.degrees(math.acos(cos_angle))
        if best is None or angle < best:
            best = angle
    return best


def outpost_truth_heights(record):
    rotors = record.get('rotors') or []
    for rotor in rotors:
        if rotor.get('mode') != 0:
            continue
        heights = []
        for link in rotor.get('links', []):
            if not re.fullmatch(r'armor_\d+', link.get('name', '')):
                continue
            pose = link['pose']
            q = tuple(pose['orientation'])
            t = np.array(pose['position'], dtype=float)
            center = t + np.array(quat_rotate(q, (0, 0, 0.0625)))
            heights.append(float(center[2]))
        return sorted(heights)
    return []


def outpost_truth_centers(record):
    rotors = record.get('rotors') or []
    for rotor in rotors:
        if rotor.get('mode') != 0:
            continue
        centers = []
        for link in rotor.get('links', []):
            if not re.fullmatch(r'armor_\d+', link.get('name', '')):
                continue
            pose = link['pose']
            q = tuple(pose['orientation'])
            t = np.array(pose['position'], dtype=float)
            centers.append(t + np.array(quat_rotate(q, (0, 0, 0.0625))))
        return centers
    return []


def blade_target_positions(record):
    rotors = record.get('rotors') or []
    for rotor in rotors:
        if rotor.get('mode') not in (1, 2):
            continue
        center = None
        blades = []
        for link in rotor.get('links', []):
            if link.get('name') == 'rotor':
                center = np.array(link['pose']['position'], dtype=float)
            elif link.get('name', '').startswith('blade_'):
                blades.append((link['name'],
                               np.array(link['pose']['position'],
                                        dtype=float)))
        return center, blades
    return None, []
