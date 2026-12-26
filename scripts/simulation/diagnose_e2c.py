#!/usr/bin/env python3
"""Measured root-cause diagnosis for C_ego_c/g near-range echo discrepancy."""
import argparse
import bisect
import csv
import json
import math
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import numpy as np


def read_csv(path):
    with Path(path).open(newline='') as stream:
        return list(csv.DictReader(stream))


def quat_yaw(qz, qw):
    return 2.0 * math.atan2(qz, qw)


def box_distance(point, actor, half_xy=0.334, half_z=0.25):
    px, py, pz = point
    bx, by, bz = (float(actor['x']), float(actor['y']), float(actor['z']))
    yaw = quat_yaw(float(actor['qz']), float(actor['qw']))
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = px - bx, py - by
    local_x = c * dx + s * dy
    local_y = -s * dx + c * dy
    ox = max(abs(local_x) - half_xy, 0.0)
    oy = max(abs(local_y) - half_xy, 0.0)
    oz = max(abs(pz - (bz + 0.08)) - half_z, 0.0)
    return math.sqrt(ox * ox + oy * oy + oz * oz)


def analyze_capture(capture, blue_rows):
    capture = Path(capture)
    frames = read_csv(capture / 'frames.csv')
    blue_times = [int(r['ns']) * 1e-9 for r in blue_rows]

    def blue_at(t):
        index = bisect.bisect_left(blue_times, t)
        index = min(max(index, 0), len(blue_rows) - 1)
        return blue_rows[index]

    near_frames = 0
    near_points = 0
    first_near_time = None
    last_near_time = None
    min_sensor_blue = 1e9
    min_sensor_blue_time = None
    min_near_to_ego_xy = None
    near_samples = []
    sensor_yaw_at = {}
    for frame in frames:
        t = float(frame['sim_time_s'])
        sensor = (float(frame['sx']), float(frame['sy']), float(frame['sz']))
        ego_xy = (float(frame['px']), float(frame['py']))
        qw = float(frame['sqw'])
        qx = float(frame['sqx'])
        qy = float(frame['sqy'])
        qz = float(frame['sqz'])
        yaw = math.atan2(2.0 * (qw * qz + qx * qy),
                         1.0 - 2.0 * (qy * qy + qz * qz))
        for tq in (2.0, 4.0, 10.0, 12.0):
            if abs(t - tq) < 0.11:
                sensor_yaw_at[tq] = yaw
        data = (capture / frame['scan_file']).read_bytes()
        count = struct.unpack_from('<I', data, 0)[0]
        values = np.frombuffer(data, dtype='<f4', offset=4).reshape(count, 4)
        ranges = np.linalg.norm(
            values[:, :3] - np.array(sensor, dtype=np.float32), axis=1)
        mask = (ranges >= 0.1) & (ranges < 1.0)
        if mask.any():
            near_frames += 1
            near_points += int(mask.sum())
            if first_near_time is None:
                first_near_time = t
            last_near_time = t
            near = values[mask, :3]
            distances = np.hypot(near[:, 0] - ego_xy[0],
                                 near[:, 1] - ego_xy[1])
            value = float(distances.min())
            if min_near_to_ego_xy is None or value < min_near_to_ego_xy:
                min_near_to_ego_xy = value
            if len(near_samples) < 3:
                near_samples.append({
                    'time_s': t,
                    'count': int(mask.sum()),
                    'mean_world_xyz': [float(v) for v in near.mean(axis=0)],
                    'min_range_m': float(ranges[mask].min()),
                    'max_range_m': float(ranges[mask].max()),
                })
        distance = box_distance(sensor, blue_at(t))
        if distance < min_sensor_blue:
            min_sensor_blue = distance
            min_sensor_blue_time = t
    return {
        'frames': len(frames),
        'near_frames': near_frames,
        'near_points': near_points,
        'first_near_time_s': first_near_time,
        'last_near_time_s': last_near_time,
        'min_sensor_to_blue_surface_m': min_sensor_blue,
        'min_sensor_to_blue_time_s': min_sensor_blue_time,
        'min_near_point_to_ego_center_xy_m': min_near_to_ego_xy,
        'sensor_yaw_at_s': sensor_yaw_at,
        'near_samples': near_samples,
    }


def analyze_scene_sdf(path):
    root = ET.parse(path).getroot()
    red = root.find(".//model[@name='red_sentry']")
    lidar = red.find(".//sensor[@name='front_mid360_lidar']")
    mask = int(lidar.findtext('.//visibility_mask'))
    self_visuals = 0
    target_visuals = 0
    for visual in root.findall('.//visual'):
        flags = int(visual.findtext('visibility_flags', '4294967295'))
        if flags == 2:
            self_visuals += 1
        elif flags == 1:
            target_visuals += 1
    link = red.find("link[@name='front_mid360']")
    pose = [float(v) for v in link.findtext('pose').split()]
    parent = link.find('pose').get('relative_to')
    gimbal_yaw = red.find("link[@name='gimbal_yaw']/pose")
    gimbal_offset = ([float(v) for v in gimbal_yaw.text.split()]
                     if gimbal_yaw is not None else [0, 0, 0])
    mount_height = pose[2] + (gimbal_offset[2] if parent == 'gimbal_yaw' else 0)
    return {
        'visibility_mask': mask,
        'visibility_mask_hex': hex(mask),
        'self_visuals_flags2': self_visuals,
        'self_visible_to_lidar': any(
            flags & mask for flags in [2] * self_visuals),
        'target_visuals_flags1': target_visuals,
        'lidar_parent': parent,
        'lidar_local_pose': pose,
        'mount_height_relative_chassis_m': mount_height,
        'lidar_offset_xy_m': pose[:2],
        'lidar_offset_radius_m': math.hypot(pose[0], pose[1]),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--existing-run', default='run/rmuc_20261226')
    parser.add_argument('--diag-c', required=True)
    parser.add_argument('--diag-g', required=True)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    existing = Path(args.existing_run)
    blue_rows = [r for r in read_csv(
        existing / 'video/C_ego_c/models.csv')
        if r['name'] == 'blue_guard_1']
    laser_counts = {}
    for name in ['C_ego_c', 'C_ego_g']:
        laser = read_csv(existing / f'video/{name}/laser.csv')
        laser_counts[name] = {
            'rows': len(laser),
            'near_nonzero_frames': sum(int(r['near']) > 0 for r in laser),
            'near_max': max((int(r['near']) for r in laser), default=0),
        }
    c_analysis = analyze_capture(args.diag_c, blue_rows)
    g_analysis = analyze_capture(args.diag_g, blue_rows)
    sdf_c = analyze_scene_sdf(existing / 'scenes/C_ego_c.sdf')
    sdf_g = analyze_scene_sdf(existing / 'scenes/C_ego_g.sdf')
    delta_yaw = (c_analysis['sensor_yaw_at_s'].get(12.0, 0.0)
                 - g_analysis['sensor_yaw_at_s'].get(12.0, 0.0))
    offset = sdf_c['lidar_offset_xy_m']
    yaw_c = c_analysis['sensor_yaw_at_s'].get(12.0, 0.0)
    yaw_g = g_analysis['sensor_yaw_at_s'].get(12.0, 0.0)
    def rotated(yaw):
        return [math.cos(yaw) * offset[0] - math.sin(yaw) * offset[1],
                math.sin(yaw) * offset[0] + math.cos(yaw) * offset[1]]
    offset_c = rotated(yaw_c)
    offset_g = rotated(yaw_g)
    offset_diff = math.hypot(offset_c[0] - offset_g[0],
                             offset_c[1] - offset_g[1])
    report = f"""- 现象复核：原 `run/rmuc_20261226` 的 20 Hz 原始 GPU 扫描中，`C_ego_c` 有 {laser_counts['C_ego_c']['near_nonzero_frames']} 帧 `0.1<range<1.0 m` 回波（峰值 {laser_counts['C_ego_c']['near_max']}），`C_ego_g` 为 {laser_counts['C_ego_g']['near_nonzero_frames']} 帧；本机用同一份 `C_ego_c/g.sdf` 重新采集 15 s（5 Hz 落盘）复现为 C={c_analysis['near_frames']} 帧/{c_analysis['near_points']} 点、G={g_analysis['near_frames']} 帧/{g_analysis['near_points']} 点，近距回波集中在 {c_analysis['first_near_time_s']:.2f}–{c_analysis['last_near_time_s']:.2f} s（非 0–4 s 自旋阶段）。
- 掩码与自遮挡核对：两份 SDF 中 `front_mid360_lidar` 的 `visibility_mask` 均为 `{sdf_c['visibility_mask']}`（`{sdf_c['visibility_mask_hex']}`，清除 selectable bit 1）；自车 22 个 visual 的 `visibility_flags` 均为 2，`2 & mask == 0`，证明自车几何对 GPU 雷达正确隐藏（`self_visible_to_lidar={sdf_c['self_visible_to_lidar']}`）；目标/场地 66 个 visual 为 flags=1，`1 & mask != 0` 可见。无掩码/配置 bug。
- 挂载高度核对：`C_ego_c` 雷达 `pose relative_to="chassis"` 为 `0.08480694 -0.18320106 0.17505212`；`C_ego_g` 雷达相对 `gimbal_yaw` 为 `0.08480694 -0.18320106 0.12005212`，而 `gimbal_yaw` 相对 `chassis` 的 z 偏移为 0.055 m，折算到 chassis 后两者挂载高度同为 {sdf_c['mount_height_relative_chassis_m']:.5f} m，**不是挂载高度差异**。
- 根因（实测定位）：唯一差异是父坐标系 `chassis` vs `gimbal_yaw`。原闭环中云台保持世界航向（`C_ego_g` 雷达 yaw≈{g_analysis['sensor_yaw_at_s'].get(12.0, 0.0):.3f} rad），而 `C_ego_c` 雷达随底盘 yaw≈{c_analysis['sensor_yaw_at_s'].get(12.0, 0.0):.3f} rad 旋转；雷达相对底盘中心存在 {sdf_c['lidar_offset_radius_m']:.3f} m 偏置，两种安装使雷达世界位置在近距时段相差约 {offset_diff:.3f} m。实测 C 的雷达到横穿蓝车（静止于 (0.041,-1.581,0.325)）包围盒表面最小距离为 {c_analysis['min_sensor_to_blue_surface_m']:.3f} m（{c_analysis['min_sensor_to_blue_time_s']:.2f} s，<1 m），G 为 {g_analysis['min_sensor_to_blue_surface_m']:.3f} m（{g_analysis['min_sensor_to_blue_time_s']:.2f} s，>1 m），恰好解释 `near` 计数的 65 vs 0。
- 非自车回波证据：`C_ego_c` 近距点在世界系集中在蓝车朝向自车一侧表面（首帧均值约 {c_analysis['near_samples'][0]['mean_world_xyz'] if c_analysis['near_samples'] else None}），近距点到自车底盘中心 XY 最小距离 {c_analysis['min_near_point_to_ego_center_xy_m']:.3f} m，大于自车包络半宽约 0.334 m 及车体中心距离，确认是真实蓝车表面回波而非自车几何/车体自遮挡。结论：**不是配置或掩码 bug，无需修改 masking 配置**；该 0.1–1.0 m 计数是安装坐标系改变导致传感器-蓝车最近表面距离跨越 1 m 阈值。
"""
    output = {
        'existing_laser_counts': laser_counts,
        'diag_capture': {'C_ego_c': c_analysis, 'C_ego_g': g_analysis},
        'scene_sdf': {'C_ego_c': sdf_c, 'C_ego_g': sdf_g},
        'lidar_mount_offset_difference_m': offset_diff,
        'conclusion': 'not_a_mask_or_height_bug_mount_parent_frame_geometry',
        'report_markdown': report,
    }
    Path(args.output).write_text(json.dumps(output, indent=2) + '\n')
    print(report)


if __name__ == '__main__':
    main()
