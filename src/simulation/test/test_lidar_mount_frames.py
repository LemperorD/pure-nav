#!/usr/bin/env python3
"""Verify prepareGuganavSimulation lidar mount + SDF-consistent vehicle_frames."""
from __future__ import annotations

import math
from pathlib import Path
import sys
import tempfile
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts/simulation'))
import prepareGuganavSimulation as prepare  # noqa: E402


def close(a, b, eps=1e-6):
    return all(abs(float(x) - float(y)) <= eps for x, y in zip(a, b))


def main():
    with tempfile.TemporaryDirectory(prefix='pure-nav-mount-frames-') as tmp:
        directory = Path(tmp)
        for robot in ('lidar_chassis_robot', 'lidar_bigyaw_robot'):
            for mount in ('chassis', 'gimbal'):
                config_path = prepare.prepare(
                    'rmul_2026', robot, 'red',
                    directory / f'{robot}_{mount}.yaml', lidar_mount=mount)
                config = yaml.safe_load(config_path.read_text())
                assert config['lidar_mount'] == mount
                assert config['vehicle_frames'] == 'vehicle_frames.yaml'
                frames_path = config_path.with_name('vehicle_frames.yaml')
                frames = yaml.safe_load(frames_path.read_text())
                assert frames['version'] == 1
                assert frames['monitor_only'] is False
                assert frames['active_mount'] == mount
                assert close(frames['extrinsics']['camera_from_optical']['orientation_xyzw'],
                             [-0.5, 0.5, -0.5, 0.5])
                assert frames['mounts']['chassis']['parent'] == 'chassis'
                assert frames['mounts']['gimbal']['parent'] in (
                    'gimbal_yaw', 'gimbal_big_yaw')
                for axis in ('yaw_big', 'roll', 'yaw_small', 'pitch'):
                    assert axis in frames['axes']
                    assert axis in frames['joints']
                model = ET.parse(config_path.with_suffix('.sdf')).getroot().find(
                    "world/model[@name='red_standard_robot1']")
                lidar_link = model.find("link[@name='front_mid360']")
                if lidar_link is None:
                    continue
                assert close(
                    frames['extrinsics']['imu_from_lidar']['position_m'],
                    [-0.011, -0.02329, 0.04412] if robot == 'lidar_chassis_robot' else [0, 0, 0])
                sensors = {s.get('name') for s in lidar_link.findall('sensor')}
                assert {'front_mid360_imu', 'front_mid360_lidar'} <= sensors
                joint = next(j for j in model.findall('joint')
                             if j.findtext('child') == 'front_mid360')
                assert joint is not None
                expected_parent = 'chassis' if mount == 'chassis' else (
                    'gimbal_yaw'
                    if model.find("link[@name='gimbal_yaw']") is not None
                    else 'gimbal_big_yaw')
                assert joint.findtext('parent') == expected_parent
                assert joint.find('pose').get('relative_to') == expected_parent
                if robot == 'lidar_chassis_robot':
                    assert close(
                        frames['joints']['yaw_big']['parent_from_axis'][
                            'position_m'], [0.0, 0.0, 0.054])
                    assert close(
                        frames['joints']['pitch']['parent_from_axis'][
                            'position_m'], [0.0, 0.0, 0.355])
                    chassis_xyz = frames['mounts']['chassis']['xyz_m']
                    gimbal_xyz = frames['mounts']['gimbal']['xyz_m']
                    assert close([a - b for a, b in
                                  zip(chassis_xyz, gimbal_xyz)],
                                 [0.0, 0.0, 0.054], 1e-5)
                    # Gimbal mount keeps the same physical nominal pose at q=0.
                    assert close(frames['mounts']['chassis']['wxyz'],
                                 frames['mounts']['gimbal']['wxyz'])
                else:
                    assert close(frames['joints']['yaw_big']['parent_from_axis'][
                        'position_m'], [0.0, 0.0, 0.055])
    print('lidar mount frames: chassis/gimbal SDF and vehicle_frames consistent')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
